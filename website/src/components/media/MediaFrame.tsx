/**
 * A framed image, GIF, video or placeholder drawing with a fixed aspect ratio.
 * focalX/focalY (percent) choose what stays in view when the frame crops.
 * Images load lazily; nothing heavy is fetched until the frame is near view.
 */
import { Maximize2, Play } from 'lucide-react';
import type { Media } from '../../content/types';
import { assetUrl } from '../../content';
import { usePlaceholders } from '../../state/PortfolioContext';
import { useViewers } from '../viewers/useViewers';
import { Art } from './Art';
import { Tag } from '../ui/Tag';

export function MediaFrame({
  media,
  ratio = '4 / 3',
  gallery,
  index = 0,
  expandable = true,
  eager = false,
  className = '',
}: {
  media: Media;
  ratio?: string;
  /** All items for prev/next in the lightbox; defaults to just this one. */
  gallery?: Media[];
  index?: number;
  expandable?: boolean;
  eager?: boolean;
  className?: string;
}) {
  const viewers = useViewers();
  const { show } = usePlaceholders();
  const style = {
    ...(ratio ? { aspectRatio: ratio } : {}),
    '--focal': `${media.focalX ?? 50}% ${media.focalY ?? 50}%`,
  } as React.CSSProperties;
  const fit = media.fit ?? 'cover';
  const isMotion = media.kind === 'video' || media.kind === 'youtube';
  const hasFile = Boolean(media.src || media.youtubeId);

  const body = (() => {
    if ((media.kind === 'image' || media.kind === 'gif') && media.src) {
      return (
        <img
          src={assetUrl(media.src)}
          alt={media.alt}
          loading={eager ? 'eager' : 'lazy'}
          decoding="async"
          className={`media__img media__img--${fit}`}
        />
      );
    }
    if (media.kind === 'video' && media.src) {
      return (
        <video
          className={`media__img media__img--${fit}`}
          src={assetUrl(media.src)}
          poster={assetUrl(media.poster)}
          muted
          playsInline
          preload="none"
          aria-label={media.alt}
        />
      );
    }
    if (media.kind === 'youtube' && media.youtubeId) {
      return (
        <img
          src={`https://i.ytimg.com/vi/${encodeURIComponent(media.youtubeId)}/hqdefault.jpg`}
          alt={media.alt}
          loading="lazy"
          className="media__img media__img--cover"
        />
      );
    }
    return (
      <div className="media__art">
        <Art name={media.art ?? 'document'} label={media.alt} />
      </div>
    );
  })();

  const tags = show && (media.placeholder || media.draft) && (
    <span className="media__tag">{media.placeholder ? <Tag tone="sample">Sample</Tag> : <Tag tone="draft">Draft</Tag>}</span>
  );

  if (!expandable) {
    return (
      <div className={`media ${className}`} style={style}>
        {body}
        {tags}
      </div>
    );
  }

  return (
    <button
      type="button"
      className={`media media--button ${className}`}
      style={style}
      onClick={() => viewers.media(gallery ?? [media], index)}
      aria-label={`Open ${media.caption ?? media.alt}`}
    >
      {body}
      {tags}
      {isMotion && (hasFile || media.placeholder) && (
        <span className="media__play" aria-hidden>
          <Play size={18} />
        </span>
      )}
      <span className="media__expand" aria-hidden>
        <Maximize2 size={14} />
      </span>
    </button>
  );
}
