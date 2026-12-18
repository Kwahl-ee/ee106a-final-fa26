/**
 * Swimlane block diagram. Columns are layers (sensors → robot). The top band
 * holds each layer's components; below it, every interface is its own row,
 * an arrow from one lane to another. Everything opens a detail modal.
 *
 * Add a block: append to a column's `blocks` in design.json.
 * Add an interface: append to `links` with from/to column indexes.
 */
import { Maximize2 } from 'lucide-react';
import type { DesignContent } from '../../content/types';
import { useViewers } from '../viewers/useViewers';

const KIND_LABEL = { topic: 'topic', action: 'action', service: 'service', tf: 'tf', data: 'input' } as const;

export function ArchitectureDiagram({ arch }: { arch: DesignContent['architecture'] }) {
  const viewers = useViewers();
  const n = arch.columns.length;
  const grid = { gridTemplateColumns: `repeat(${n}, minmax(0, 1fr))` };

  return (
    <figure className="arch">
      <div className="arch__head">
        <div>
          <h3 className="card-title">{arch.title}</h3>
          <p className="caption">{arch.caption}</p>
        </div>
        {arch.fullGraph?.src && (
          <button type="button" className="btn btn--ghost btn--sm" onClick={() => viewers.media([arch.fullGraph!])}>
            <Maximize2 size={14} /> Full node graph
          </button>
        )}
      </div>

      <p className="arch__hint mono">Swipe sideways to see every layer.</p>
      <div className="arch__scroll">
      <div className="arch__body" style={{ minWidth: n * 110 }}>
      <div className="arch__guides" style={grid} aria-hidden>
        {arch.columns.map((c) => (
          <span key={c.id} />
        ))}
      </div>
      <div className="arch__lanes" style={grid}>
        {arch.columns.map((col) => (
          <div key={col.id} className="arch__lane">
            <h4 className="arch__lane-title mono">{col.title}</h4>
            {col.blocks.map((b) => (
              <button
                key={b.id}
                type="button"
                className={`arch-block arch-block--${b.role}`}
                onClick={() => viewers.detail(b.detail, col.title)}
              >
                <span className="arch-block__title">{b.title}</span>
                {b.subtitle && <span className="arch-block__sub mono">{b.subtitle.replace(/([_./])/g, '$1\u200b')}</span>}
              </button>
            ))}
          </div>
        ))}
      </div>

      <div className="arch__links" role="list" aria-label="Interfaces between layers">
        {arch.links.map((l) => {
          const lo = Math.min(l.from, l.to);
          const hi = Math.max(l.from, l.to);
          const rightward = l.to >= l.from;
          return (
            <div key={l.id} className="arch__row" style={grid} role="listitem">
              <button
                type="button"
                className={`arch-link arch-link--${l.kind}${rightward ? '' : ' is-left'}${l.twoWay ? ' is-both' : ''}`}
                style={{ gridColumn: `${lo + 1} / ${hi + 2}`, ['--span' as string]: hi - lo + 1 }}
                onClick={() => viewers.detail(l.detail, KIND_LABEL[l.kind])}
                title={`${arch.columns[l.from]?.title} → ${arch.columns[l.to]?.title}`}
                aria-label={`${l.label}: ${arch.columns[l.from]?.title} to ${arch.columns[l.to]?.title}`}
              >
                <span className="arch-link__line" aria-hidden />
                <span className="arch-link__pill mono">{l.label}</span>
              </button>
            </div>
          );
        })}
      </div>

      </div>
      </div>

      <figcaption className="arch__legend mono">
        <span><i className="lg lg--ours" /> our node</span>
        <span><i className="lg lg--external" /> course / ROS</span>
        <span><i className="lg lg--action" /> action</span>
        <span><i className="lg lg--topic" /> topic</span>
        <span><i className="lg lg--service" /> service</span>
      </figcaption>
    </figure>
  );
}
