/** Full-screen image/GIF/video viewer with previous/next and click-to-zoom. */
import { useEffect, useState } from 'react';
import { ChevronLeft, ChevronRight, ZoomIn, ZoomOut } from 'lucide-react';
import type { Media } from '../../content/types';
import { assetUrl } from '../../content';
import { Art } from '../media/Art';

export function Lightbox({ items, start }: { items: Media[]; start: number }) {
  const [index, setIndex] = useState(start);
  const [zoomed, setZoomed] = useState(false);
  const item = items[index];
  const many = items.length > 1;

  const go = (delta: number) => {
    setZoomed(false);
    setIndex((i) => (i + delta + items.length) % items.length);
  };

  useEffect(() => {
    if (!many) return;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'ArrowRight') go(1);
      if (e.key === 'ArrowLeft') go(-1);
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  });

  return (
    <div className="lightbox">
      <div className={`lightbox__stage${zoomed ? ' is-zoomed' : ''}`}>
        <MediaBody item={item} zoomed={zoomed} />
      </div>
      <div className="lightbox__bar">
        <p className="lightbox__caption">
          {item.caption ?? item.alt}
          {many && <span className="mono lightbox__count">{` ${index + 1} / ${items.length}`}</span>}
        </p>
        <div className="lightbox__controls">
          {(item.kind === 'image' || item.kind === 'gif') && item.src && (
            <button type="button" className="icon-btn" onClick={() => setZoomed((z) => !z)} aria-label={zoomed ? 'Fit to screen' : 'Zoom to full size'}>
              {zoomed ? <ZoomOut size={18} /> : <ZoomIn size={18} />}
            </button>
          )}
          {many && (
            <>
              <button type="button" className="icon-btn" onClick={() => go(-1)} aria-label="Previous">
                <ChevronLeft size={18} />
              </button>
              <button type="button" className="icon-btn" onClick={() => go(1)} aria-label="Next">
                <ChevronRight size={18} />
              </button>
            </>
          )}
        </div>
      </div>
    </div>
  );
}

function MediaBody({ item, zoomed }: { item: Media; zoomed: boolean }) {
  if (item.kind === 'video' && item.src) {
    return <video key={item.src} src={assetUrl(item.src)} poster={assetUrl(item.poster)} controls autoPlay playsInline className="lightbox__media" />;
  }
  if (item.kind === 'youtube' && item.youtubeId) {
    return (
      <iframe
        className="lightbox__iframe"
        src={`https://www.youtube-nocookie.com/embed/${encodeURIComponent(item.youtubeId)}?autoplay=1&rel=0`}
        title={item.alt}
        allow="autoplay; encrypted-media; picture-in-picture; fullscreen"
        allowFullScreen
      />
    );
  }
  if (item.src && (item.kind === 'image' || item.kind === 'gif')) {
    return <img src={assetUrl(item.src)} alt={item.alt} className={`lightbox__media${zoomed ? ' is-zoomed' : ''}`} />;
  }
  return (
    <div className="lightbox__placeholder">
      <Art name={item.art ?? 'video'} label={item.alt} />
      <p className="mono">Placeholder: add this file in Developer Mode or content/data.</p>
    </div>
  );
}
