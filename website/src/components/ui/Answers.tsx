/**
 * The lettered report answers, (a) (b) (c) ..., stacked in one panel.
 *
 * On wide screens the panel takes the height of its row (see .pane--fit-* in
 * sections.css) and scrolls inside; the chips at the top jump to an answer
 * and show which one is being read. On narrow screens everything simply
 * flows down the page. `extra` adds non-answer blocks (e.g. a parts list).
 */
import { useCallback, useEffect, useId, useRef, useState, type ReactNode } from 'react';
import type { Answer } from '../../content/types';
import { usePlaceholders } from '../../state/PortfolioContext';
import { Tag } from './Tag';

export interface ExtraTab {
  id: string;
  label: string;
  content: ReactNode;
}

interface Block {
  id: string;
  letter: string;
  title: string;
  draft?: boolean;
  body: ReactNode;
}

function answerBody(a: Answer) {
  return (
    <>
      {a.paragraphs?.map((p, i) => (
        <p key={i}>{p}</p>
      ))}
      {a.bullets && (
        <ul className="bullets">
          {a.bullets.map((b, i) => (
            <li key={i}>{b}</li>
          ))}
        </ul>
      )}
    </>
  );
}

export function AnswerTabs({ items, extra = [], heading = 'Report questions' }: { items: Answer[]; extra?: ExtraTab[]; heading?: string }) {
  const { visible, show } = usePlaceholders();
  const uid = useId().replace(/:/g, '');
  const blocks: Block[] = [
    ...visible(items).map((a) => ({ id: a.id, letter: a.letter, title: a.title, draft: a.draft, body: answerBody(a) })),
    ...extra.map((x) => ({ id: x.id, letter: '', title: x.label, body: x.content })),
  ];
  const panelRef = useRef<HTMLDivElement>(null);
  const [active, setActive] = useState(0);
  const [fade, setFade] = useState(false);

  const sync = useCallback(() => {
    const panel = panelRef.current;
    if (!panel) return;
    const scrollable = panel.scrollHeight > panel.clientHeight + 2;
    setFade(scrollable && panel.scrollTop + panel.clientHeight < panel.scrollHeight - 8);
    if (!scrollable) return;
    const sections = Array.from(panel.querySelectorAll<HTMLElement>('[data-qa]'));
    const top = panel.getBoundingClientRect().top;
    let current = 0;
    sections.forEach((s, i) => {
      if (s.getBoundingClientRect().top - top <= 40) current = i;
    });
    if (panel.scrollTop + panel.clientHeight >= panel.scrollHeight - 4) current = sections.length - 1;
    setActive(current);
  }, []);

  useEffect(() => {
    const panel = panelRef.current;
    if (!panel) return;
    sync();
    const ro = new ResizeObserver(sync);
    ro.observe(panel);
    return () => ro.disconnect();
  }, [sync, blocks.length]);

  const jump = (i: number) => {
    const panel = panelRef.current;
    const target = document.getElementById(`${uid}-${i}`);
    if (!panel || !target) return;
    setActive(i);
    const reduce = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    if (panel.scrollHeight > panel.clientHeight + 2) {
      const offset = target.getBoundingClientRect().top - panel.getBoundingClientRect().top + panel.scrollTop;
      panel.scrollTo({ top: offset, behavior: reduce ? 'auto' : 'smooth' });
    } else {
      target.scrollIntoView({ behavior: reduce ? 'auto' : 'smooth', block: 'start' });
    }
  };

  if (!blocks.length) return null;

  return (
    <div className="qa">
      <p className="pane__label">{heading}</p>
      <nav className="qa__tabs" aria-label={`${heading}: jump to`}>
        {blocks.map((b, i) => (
          <button
            key={b.id}
            type="button"
            className={`qa__tab${i === active ? ' is-active' : ''}`}
            aria-current={i === active ? 'true' : undefined}
            onClick={() => jump(i)}
          >
            {b.letter && <span className="qa__letter mono">{b.letter}</span>}
            <span className="qa__tab-text">{b.title}</span>
          </button>
        ))}
      </nav>
      <div className={`qa__panel${fade ? ' has-more' : ''}`} ref={panelRef} onScroll={sync} tabIndex={0} aria-label={heading}>
        {blocks.map((b, i) => (
          <section key={b.id} id={`${uid}-${i}`} data-qa className="qa__block">
            <h3 className="qa__title">
              {b.letter && <span className="answer__letter mono">({b.letter})</span>} {b.title}
              {show && b.draft && <Tag tone="draft">Draft</Tag>}
            </h3>
            {b.body}
          </section>
        ))}
      </div>
    </div>
  );
}
