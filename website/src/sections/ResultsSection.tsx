import { useState } from 'react';
import { Section } from '../components/layout/Section';
import { AnswerTabs } from '../components/ui/Answers';
import { MediaStage } from '../components/media/MediaStage';
import { RunRecordPlot } from '../components/diagrams/RunRecordPlot';
import { usePlaceholders, usePortfolio } from '../state/PortfolioContext';

export function ResultsSection() {
  const { data } = usePortfolio();
  const { visible } = usePlaceholders();
  const results = data.results;
  const gallery = visible(results.gallery);
  const [tab, setTab] = useState<'media' | 'run'>('media');

  return (
    <Section id="results" number={4} sectionKey="results" title={results.title} lead={results.lead}>
      <div className="row row--results">
        <div className="pane pane--fit-lg">
          <AnswerTabs items={results.answers} />
        </div>

        <div className="pane">
          <div className="pane__head">
            <p className="pane__label">Pictures, video and data</p>
            <div className="seg" role="tablist" aria-label="Media">
              <button type="button" role="tab" aria-selected={tab === 'media'} className={tab === 'media' ? 'is-active' : ''} onClick={() => setTab('media')}>
                Photos and video
              </button>
              <button type="button" role="tab" aria-selected={tab === 'run'} className={tab === 'run' ? 'is-active' : ''} onClick={() => setTab('run')}>
                Run replay
              </button>
            </div>
          </div>
          <div role="tabpanel">
            {tab === 'media' ? (
              <MediaStage items={gallery} />
            ) : (
              <RunRecordPlot src={results.runRecord.data} title={results.runRecord.title} caption={results.runRecord.caption} />
            )}
          </div>
          <dl className="stats">
            {visible(results.stats).map((s) => (
              <div key={s.id} className="stat">
                <dt className="stat__value">{s.value}</dt>
                <dd>
                  <span className="stat__label">{s.label}</span>
                  {s.note && <span className="stat__note">{s.note}</span>}
                </dd>
              </div>
            ))}
          </dl>
        </div>
      </div>
    </Section>
  );
}
