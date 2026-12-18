import { ArrowDown, Image as ImageIcon, RotateCcw } from 'lucide-react';
import { Section } from '../components/layout/Section';
import { AnswerTabs } from '../components/ui/Answers';
import { MediaFrame } from '../components/media/MediaFrame';
import { HardwareSchematic } from '../components/diagrams/HardwareSchematic';
import { usePortfolio } from '../state/PortfolioContext';
import { useViewers } from '../components/viewers/useViewers';

export function ImplementationSection() {
  const { data } = usePortfolio();
  const viewers = useViewers();
  const impl = data.implementation;
  const { process, hardware } = impl;

  const partsTable = (
    <table className="table table--parts">
      <caption className="sr-only">Parts used</caption>
      <thead>
        <tr>
          <th scope="col">Part</th>
          <th scope="col">Qty</th>
        </tr>
      </thead>
      <tbody>
        {impl.parts.map((p) => (
          <tr key={p.id}>
            <td>
              {p.name}
              <span className="table__sub">{p.role}</span>
            </td>
            <td className="mono">{p.qty}</td>
          </tr>
        ))}
      </tbody>
    </table>
  );

  return (
    <Section id="implementation" number={3} sectionKey="implementation" title={impl.title} lead={impl.lead}>
      <div className="row row--impl">
        <div className="pane pane--fit-xl">
          <AnswerTabs items={impl.answers} extra={[{ id: 'impl-parts-tab', label: 'Parts list', content: partsTable }]} />
        </div>

        <div className="pane flow-pane">
          <div className="pane__head">
            <div>
              <p className="pane__label">Software flow</p>
              <h3 className="card-title">{process.title}</h3>
              <p className="caption">{process.caption}</p>
            </div>
            {process.overview?.src && (
              <button type="button" className="btn btn--ghost btn--sm" onClick={() => viewers.media([process.overview!])}>
                <ImageIcon size={14} /> Overview
              </button>
            )}
          </div>
          <ol className="flow">
            {process.steps.map((step, i) => (
              <li key={step.id} className="flow__item">
                <button type="button" className="flow__step" onClick={() => viewers.detail(step.detail, `Step ${step.number} of ${process.steps.length}`)}>
                  <span className="flow__n mono">{step.number}</span>
                  <span className="flow__text">
                    <span className="flow__title">{step.title}</span>
                    <span className="flow__short">{step.short}</span>
                  </span>
                </button>
                {i < process.steps.length - 1 && (
                  <span className="flow__arrow" aria-hidden>
                    <ArrowDown size={13} />
                  </span>
                )}
              </li>
            ))}
          </ol>
          <p className="flow__cycle mono">
            <RotateCcw size={13} aria-hidden /> ready for the next recipe
          </p>
        </div>

        <div className="pane">
          <div className="pane__head">
            <div>
              <p className="pane__label">Hardware</p>
              <h3 className="card-title">{hardware.title}</h3>
              <p className="caption">{hardware.caption}</p>
            </div>
          </div>
          {hardware.image.src ? (
            <MediaFrame media={hardware.image} ratio="1 / 1" />
          ) : (
            <button
              type="button"
              className="schematic-btn"
              aria-label="Open the work cell description"
              onClick={() =>
                viewers.detail(
                  { title: hardware.title, summary: hardware.caption, sections: hardware.callouts.map((c) => ({ id: c.id, heading: c.label, paragraphs: [c.text] })) },
                  'Work cell',
                )
              }
            >
              <HardwareSchematic />
            </button>
          )}
          <dl className="callouts">
            {hardware.callouts.map((c) => (
              <div key={c.id}>
                <dt>{c.label}</dt>
                <dd>{c.text}</dd>
              </div>
            ))}
          </dl>
        </div>
      </div>
    </Section>
  );
}
