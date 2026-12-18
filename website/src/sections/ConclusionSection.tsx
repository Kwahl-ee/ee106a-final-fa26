import { Section } from '../components/layout/Section';
import { Tag } from '../components/ui/Tag';
import { usePlaceholders, usePortfolio } from '../state/PortfolioContext';

export function ConclusionSection() {
  const { data } = usePortfolio();
  const { show } = usePlaceholders();
  const c = data.conclusion;

  return (
    <Section id="conclusion" number={5} sectionKey="conclusion" title={c.title} lead={c.lead}>
      <div className="row row--three">
        {c.columns.map((col) => (
          <article key={col.id} className="pane pane--text">
            <h3 className="answer__title">
              <span className="answer__letter mono">({col.letter})</span> {col.title}
              {show && col.draft && <Tag tone="draft">Draft</Tag>}
            </h3>
            {col.paragraphs?.map((p, i) => (
              <p key={i} className="panel__p">
                {p}
              </p>
            ))}
            {col.bullets && (
              <ul className="bullets">
                {col.bullets.map((b, i) => (
                  <li key={i}>{b}</li>
                ))}
              </ul>
            )}
          </article>
        ))}
      </div>
    </Section>
  );
}
