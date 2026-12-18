import { Maximize2 } from 'lucide-react';
import type { RequirementRow } from '../content/types';
import { Section } from '../components/layout/Section';
import { AnswerTabs } from '../components/ui/Answers';
import { MediaFrame } from '../components/media/MediaFrame';
import { Tag } from '../components/ui/Tag';
import { usePlaceholders, usePortfolio } from '../state/PortfolioContext';
import { useViewers } from '../components/viewers/useViewers';

const STATUS_TONE: Record<RequirementRow['status'], 'ok' | 'warn' | 'bad' | 'neutral'> = {
  Met: 'ok',
  Partial: 'warn',
  'Not met': 'bad',
  'Not attempted': 'neutral',
};

export function IntroSection() {
  const { data } = usePortfolio();
  const { show } = usePlaceholders();
  const viewers = useViewers();
  const intro = data.intro;
  const req = intro.requirements;

  return (
    <Section id="introduction" number={1} sectionKey="intro" title={intro.title} lead={intro.lead}>
      <div className="row row--intro">
        {/* Text column: sized by its neighbors, scrolls only if it must. */}
        <div className="pane pane--fit-xl">
          <AnswerTabs items={intro.answers} />
        </div>

        <button type="button" className="pane pane--button chart-card" onClick={() => viewers.pdf(req.pdf, req.title)} aria-label={`Open ${req.title} as a PDF`}>
          <div className="pane__head">
            <div>
              <p className="pane__label">Requirements</p>
              <h3 className="card-title">{req.title}</h3>
            </div>
            <span className="chart-card__icons">
              {show && req.sampleLabel && <Tag tone="sample">{req.sampleLabel}</Tag>}
              <span className="icon-chip" aria-hidden>
                <Maximize2 size={15} />
              </span>
            </span>
          </div>
          <table className="req-table">
            <thead>
              <tr>
                <th scope="col">Goal</th>
                <th scope="col">Target</th>
                <th scope="col">Status</th>
              </tr>
            </thead>
            <tbody>
              {req.rows.map((r) => (
                <tr key={r.id}>
                  <th scope="row">
                    <span className="req-table__name">{r.requirement}</span>
                    <span className="req-table__kind mono">{r.kind}</span>
                  </th>
                  <td>{r.target}</td>
                  <td>
                    <Tag tone={STATUS_TONE[r.status]}>{r.status}</Tag>
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
          <span className="pane__foot">Click for the full chart with the approach for each goal (PDF)</span>
        </button>

        <div className="pane pane--fit-md media-pane">
          <p className="pane__label">The robot</p>
          <MediaFrame media={intro.demo} ratio="" eager className="media-pane__frame" />
          {intro.demo.caption && <p className="caption">{intro.demo.caption}</p>}
          {intro.facts.length > 0 && (
            <dl className="spec-list">
              {intro.facts.map((f) => (
                <div key={f.id}>
                  <dt>{f.label}</dt>
                  <dd>{f.value}</dd>
                </div>
              ))}
            </dl>
          )}
        </div>
      </div>
    </Section>
  );
}
