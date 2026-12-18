import { usePortfolio } from '../../state/PortfolioContext';
import { ExternalLink } from '../ui/ExternalLink';
import { BrandIcon } from '../ui/BrandIcon';

export function Footer() {
  const { data } = usePortfolio();
  const { meta } = data;
  return (
    <footer className="site-footer">
      <div className="container site-footer__inner">
        <div>
          <p className="site-footer__title">{meta.siteTitle}</p>
          <p className="caption">{meta.courseLine}</p>
        </div>
        <p className="caption site-footer__text">{meta.footer}</p>
        <div className="site-footer__right">
          <ExternalLink href={meta.repoUrl} label="Project repository on GitHub" className="btn btn--ghost btn--sm">
            <BrandIcon kind="github" size={14} /> Repository
          </ExternalLink>
          <span className="caption mono">Updated {meta.lastUpdated}</span>
        </div>
      </div>
    </footer>
  );
}
