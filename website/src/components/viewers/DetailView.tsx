/** Renders a Detail (diagram block, process step, node) inside a modal. */
import { FileCode2 } from 'lucide-react';
import type { Detail } from '../../content/types';
import { usePortfolio } from '../../state/PortfolioContext';
import { MediaFrame } from '../media/MediaFrame';
import { ExternalLink } from '../ui/ExternalLink';

export function DetailView({ detail }: { detail: Detail }) {
  const { data } = usePortfolio();
  return (
    <div className="detail">
      {detail.subtitle && <p className="detail__subtitle mono">{detail.subtitle}</p>}
      {detail.summary && <p className="detail__summary">{detail.summary}</p>}

      {detail.sections.map((s) => (
        <section key={s.id} className="detail__section">
          <h3 className="detail__heading">{s.heading}</h3>
          {s.paragraphs?.map((p, i) => (
            <p key={i}>{p}</p>
          ))}
          {s.bullets && (
            <ul className="bullets">
              {s.bullets.map((b, i) => (
                <li key={i}>{b}</li>
              ))}
            </ul>
          )}
          {s.pipeline && (
            <ol className="pipeline">
              {s.pipeline.map((p, i) => (
                <li key={p.id} className="pipeline__step">
                  <span className="pipeline__n mono">{String(i + 1).padStart(2, '0')}</span>
                  <div>
                    <strong>{p.title}</strong>
                    {p.text && <p>{p.text}</p>}
                  </div>
                </li>
              ))}
            </ol>
          )}
          {s.formulas && (
            <dl className="formulas">
              {s.formulas.map((f) => (
                <div key={f.id} className="formula">
                  <dt>{f.label}</dt>
                  <dd>
                    <code className="formula__expr">{f.expr}</code>
                    {f.note && <span className="formula__note">{f.note}</span>}
                  </dd>
                </div>
              ))}
            </dl>
          )}
          {s.code && (
            <pre className="code">
              <code>{s.code}</code>
            </pre>
          )}
          {s.table && (
            <div className="table-wrap">
              <table className="table">
                <thead>
                  <tr>
                    {s.table.columns.map((c) => (
                      <th key={c}>{c}</th>
                    ))}
                  </tr>
                </thead>
                <tbody>
                  {s.table.rows.map((r, i) => (
                    <tr key={i}>
                      {r.map((c, j) => (
                        <td key={j}>{c}</td>
                      ))}
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          )}
          {s.media && (
            <div className="detail__media">
              <MediaFrame media={s.media} ratio="16 / 9" />
            </div>
          )}
        </section>
      ))}

      {detail.files && detail.files.length > 0 && (
        <section className="detail__section">
          <h3 className="detail__heading">Source</h3>
          <ul className="file-list">
            {detail.files.map((f) => (
              <li key={f}>
                <ExternalLink href={`${data.meta.repoUrl}/blob/${data.meta.repoBranch}/${f}`} label={f} className="file-link">
                  <FileCode2 size={14} /> <span className="mono">{f}</span>
                </ExternalLink>
              </li>
            ))}
          </ul>
        </section>
      )}
    </div>
  );
}
