/**
 * Assembles the portfolio from the JSON files in ./data and provides helpers
 * for turning content paths into URLs.
 */
import meta from './data/meta.json';
import intro from './data/intro.json';
import design from './data/design.json';
import implementation from './data/implementation.json';
import results from './data/results.json';
import conclusion from './data/conclusion.json';
import team from './data/team.json';
import appendix from './data/appendix.json';
import type { MetaContent, Portfolio, SectionKey } from './types';

export const initialPortfolio: Portfolio = {
  meta,
  intro,
  design,
  implementation,
  results,
  conclusion,
  team,
  appendix,
} as Portfolio;

/** The seven report sections, in page order, with their anchor ids and nav labels. */
export const SECTIONS: { key: Exclude<SectionKey, 'meta'>; id: string; label: string }[] = [
  { key: 'intro', id: 'introduction', label: 'Introduction' },
  { key: 'design', id: 'design', label: 'Design' },
  { key: 'implementation', id: 'implementation', label: 'Implementation' },
  { key: 'results', id: 'results', label: 'Results' },
  { key: 'conclusion', id: 'conclusion', label: 'Conclusion' },
  { key: 'team', id: 'team', label: 'Team' },
  { key: 'appendix', id: 'appendix', label: 'Appendix' },
];

/**
 * "assets/x.jpg" -> URL that works under the GitHub Pages sub-path.
 * Full URLs and data/blob URLs pass through unchanged.
 */
export function assetUrl(path: string | undefined): string {
  if (!path) return '';
  if (/^(https?:|data:|blob:)/.test(path)) return path;
  return `${import.meta.env.BASE_URL}${path.replace(/^\.?\//, '')}`;
}

/**
 * Resolves appendix-style links:
 *   repo:src/a.py      -> <repo>/blob/<branch>/src/a.py
 *   repo-tree:folder   -> <repo>/tree/<branch>/folder
 *   assets/...         -> local asset URL
 */
export function resolveHref(href: string, meta: MetaContent): string {
  if (href.startsWith('repo:')) return `${meta.repoUrl}/blob/${meta.repoBranch}/${href.slice(5)}`;
  if (href.startsWith('repo-tree:')) {
    const rest = href.slice(10);
    return `${meta.repoUrl}/tree/${meta.repoBranch}${rest ? `/${rest}` : ''}`;
  }
  return assetUrl(href);
}

export function isExternal(url: string): boolean {
  return /^https?:\/\//.test(url) && !url.startsWith(window.location.origin);
}
