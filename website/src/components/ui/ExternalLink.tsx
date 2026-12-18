/**
 * A link to another website. Clicking opens a small confirmation modal with an
 * explicit "Open in new tab"; the href stays real so middle-click and
 * "copy link" still work.
 */
import type { ReactNode } from 'react';
import { useViewers } from '../viewers/useViewers';

export function ExternalLink({
  href,
  label,
  className,
  children,
}: {
  href: string;
  label: string;
  className?: string;
  children: ReactNode;
}) {
  const viewers = useViewers();
  return (
    <a
      href={href}
      className={className}
      target="_blank"
      rel="noopener noreferrer"
      onClick={(e) => {
        if (e.metaKey || e.ctrlKey || e.shiftKey || e.button !== 0) return;
        e.preventDefault();
        viewers.external(href, label);
      }}
    >
      {children}
    </a>
  );
}
