/** A report section: anchor, number, title, lead and (in Developer Mode) an edit button. */
import type { ReactNode } from 'react';
import { Pencil } from 'lucide-react';
import type { SectionKey } from '../../content/types';
import { usePortfolio } from '../../state/PortfolioContext';
import { useEditorActions } from '../../state/editorBridge';

export function Section({
  id,
  number,
  sectionKey,
  title,
  lead,
  children,
}: {
  id: string;
  number: number;
  sectionKey: SectionKey;
  title: string;
  lead?: string;
  children: ReactNode;
}) {
  const { editing, dirty } = usePortfolio();
  const editor = useEditorActions();
  return (
    <section id={id} className="section" tabIndex={-1} aria-labelledby={`${id}-title`}>
      <div className="container">
        <header className="section__head">
          <span className="section__num mono">{String(number).padStart(2, '0')}</span>
          <div className="section__titles">
            <h2 id={`${id}-title`} className="section__title">
              {title}
              {editing && editor && (
                <button type="button" className="edit-btn" onClick={() => editor.editSection(sectionKey)} aria-label={`Edit ${title}`}>
                  <Pencil size={13} />
                  {dirty.includes(sectionKey) && <span className="edit-btn__dot" aria-label="unsaved" />}
                </button>
              )}
            </h2>
            {lead && <p className="section__lead">{lead}</p>}
          </div>
        </header>
        {children}
      </div>
    </section>
  );
}
