/**
 * The large media container of the Results section: one big frame and a strip
 * of thumbnails underneath. Clicking the big frame opens the lightbox.
 */
import { useState } from 'react';
import type { Media } from '../../content/types';
import { assetUrl } from '../../content';
import { Art } from './Art';
import { MediaFrame } from './MediaFrame';

function Thumb({ m }: { m: Media }) {
  if ((m.kind === 'image' || m.kind === 'gif') && m.src) {
    return <img src={assetUrl(m.src)} alt="" loading="lazy" className="media__img media__img--cover" style={{ objectPosition: `${m.focalX ?? 50}% ${m.focalY ?? 50}%` }} />;
  }
  if (m.kind === 'youtube' && m.youtubeId) {
    return <img src={`https://i.ytimg.com/vi/${encodeURIComponent(m.youtubeId)}/default.jpg`} alt="" loading="lazy" className="media__img media__img--cover" />;
  }
  return (
    <span className="media__art">
      <Art name={m.art ?? (m.kind === 'video' || m.kind === 'youtube' ? 'video' : 'document')} grid={false} label="" />
    </span>
  );
}

export function MediaStage({ items }: { items: Media[] }) {
  const [index, setIndex] = useState(0);
  if (!items.length) return null;
  const i = Math.min(index, items.length - 1);
  const current = items[i];
  return (
    <div className="stage">
      <MediaFrame key={current.id} media={current} gallery={items} index={i} ratio="16 / 9" className="stage__main" />
      <p className="stage__caption">
        <span className="mono stage__count">
          {i + 1} / {items.length}
        </span>
        {current.caption ?? current.alt}
      </p>
      <ul className="stage__strip" aria-label="Choose a picture or video">
        {items.map((m, n) => (
          <li key={m.id}>
            <button type="button" className={`stage__thumb${n === i ? ' is-active' : ''}`} onClick={() => setIndex(n)} aria-label={m.caption ?? m.alt} aria-current={n === i ? 'true' : undefined}>
              <Thumb m={m} />
            </button>
          </li>
        ))}
      </ul>
    </div>
  );
}
