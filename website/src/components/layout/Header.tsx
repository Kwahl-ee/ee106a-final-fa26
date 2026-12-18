/** Slim sticky header: site title on the left, section links on the right. */
import { useEffect, useState } from 'react';
import { Menu, X } from 'lucide-react';
import { SECTIONS } from '../../content';
import { usePortfolio } from '../../state/PortfolioContext';

/** Highlights the section whose top part is in view. */
function useActiveSection(ids: string[]) {
  const [active, setActive] = useState(ids[0]);
  useEffect(() => {
    const els = ids.map((id) => document.getElementById(id)).filter(Boolean) as HTMLElement[];
    const visible = new Map<string, boolean>();
    const io = new IntersectionObserver(
      (entries) => {
        entries.forEach((e) => visible.set(e.target.id, e.isIntersecting));
        const first = ids.find((id) => visible.get(id));
        if (first) setActive(first);
      },
      { rootMargin: '-35% 0px -60% 0px' },
    );
    els.forEach((el) => io.observe(el));
    return () => io.disconnect();
  }, [ids]);
  return active;
}

const IDS = SECTIONS.map((s) => s.id);

export function scrollToSection(id: string) {
  const el = document.getElementById(id);
  if (!el) return;
  const reduce = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
  el.scrollIntoView({ behavior: reduce ? 'auto' : 'smooth', block: 'start' });
  history.replaceState(null, '', `#${id}`);
  // Lazy content (images, the run plot) can load during the scroll and move
  // the target; once scrolling stops, snap to where the section is now.
  let done = false;
  const settle = () => {
    if (done) return;
    done = true;
    window.removeEventListener('scrollend', settle);
    el.scrollIntoView({ behavior: 'auto', block: 'start' });
  };
  window.addEventListener('scrollend', settle, { once: true });
  window.setTimeout(settle, 1500);
  // Hand keyboard focus to the section so Tab continues from there.
  el.focus({ preventScroll: true });
}

export function Header() {
  const { data } = usePortfolio();
  const active = useActiveSection(IDS);
  const [open, setOpen] = useState(false);

  useEffect(() => {
    if (!open) return;
    const onKey = (e: KeyboardEvent) => e.key === 'Escape' && setOpen(false);
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [open]);

  const go = (id: string) => (e: React.MouseEvent) => {
    e.preventDefault();
    setOpen(false);
    scrollToSection(id);
  };

  return (
    <header className="site-header">
      <div className="site-header__inner">
        <a href="#introduction" className="site-header__brand" onClick={go('introduction')}>
          {data.meta.siteTitle}
        </a>
        <nav aria-label="Sections" className={`site-nav${open ? ' is-open' : ''}`} id="site-nav">
          <ul>
            {SECTIONS.map((s) => (
              <li key={s.id}>
                <a href={`#${s.id}`} onClick={go(s.id)} aria-current={active === s.id ? 'true' : undefined} className={active === s.id ? 'is-active' : ''}>
                  {s.label}
                </a>
              </li>
            ))}
          </ul>
        </nav>
        <button
          type="button"
          className="icon-btn site-header__toggle"
          aria-expanded={open}
          aria-controls="site-nav"
          aria-label={open ? 'Close menu' : 'Open menu'}
          onClick={() => setOpen((o) => !o)}
        >
          {open ? <X size={20} /> : <Menu size={20} />}
        </button>
      </div>
    </header>
  );
}
