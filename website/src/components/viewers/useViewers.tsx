/**
 * Shortcuts for opening each kind of viewer in the shared modal system.
 * Heavy viewers (the PDF viewer) are code-split and load on first use.
 */
import { lazy, Suspense, useMemo } from 'react';
import { ExternalLink as ExternalIcon } from 'lucide-react';
import { useModal } from '../modal/ModalProvider';
import type { Detail, Media } from '../../content/types';
import { Lightbox } from './Lightbox';
import { DetailView } from './DetailView';

const PdfViewer = lazy(() => import('./PdfViewer'));

export function useViewers() {
  const modal = useModal();

  return useMemo(
    () => ({
      media(items: Media[], index = 0) {
        const item = items[index];
        return modal.open({
          title: item.caption ?? item.alt,
          kicker: item.kind === 'youtube' || item.kind === 'video' ? 'Video' : 'Image',
          size: 'full',
          bare: true,
          render: () => <Lightbox items={items} start={index} />,
        });
      },
      pdf(src: string, title: string) {
        return modal.open({
          title,
          kicker: 'PDF',
          size: 'xl',
          bare: true,
          render: () => (
            <Suspense fallback={<p className="pdf__msg mono">Loading viewer…</p>}>
              <PdfViewer src={src} title={title} />
            </Suspense>
          ),
        });
      },
      detail(detail: Detail, kicker?: string) {
        return modal.open({
          title: detail.title,
          kicker,
          size: 'lg',
          render: () => <DetailView detail={detail} />,
        });
      },
      external(href: string, label: string) {
        let host = href;
        try {
          host = new URL(href).host;
        } catch {
          /* keep raw */
        }
        return modal.open({
          title: 'Open external site',
          kicker: host,
          size: 'sm',
          render: (close) => (
            <div className="external">
              <p>
                <strong>{label}</strong> opens on another website in a new tab.
              </p>
              <p className="external__url mono">{href}</p>
              <div className="external__actions">
                <button type="button" className="btn btn--ghost" onClick={close}>
                  Stay here
                </button>
                <a className="btn btn--primary" href={href} target="_blank" rel="noopener noreferrer" onClick={close} data-autofocus>
                  Open in new tab <ExternalIcon size={14} />
                </a>
              </div>
            </div>
          ),
        });
      },
    }),
    [modal],
  );
}
