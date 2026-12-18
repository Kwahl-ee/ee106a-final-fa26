import type { ReactNode } from 'react';

/** Small mono label. Used sparingly: status, Sample, Draft. */
export function Tag({ tone = 'neutral', children }: { tone?: 'neutral' | 'ok' | 'warn' | 'bad' | 'sample' | 'draft' | 'accent'; children: ReactNode }) {
  return <span className={`tag tag--${tone}`}>{children}</span>;
}
