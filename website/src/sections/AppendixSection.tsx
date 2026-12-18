import { Download, ExternalLink as ExtIcon, FileText, Image as ImageIcon, List, Video } from 'lucide-react';
import type { AppendixGroup, AppendixItem } from '../content/types';
import { Section } from '../components/layout/Section';
import { Tag } from '../components/ui/Tag';
import { ExternalLink } from '../components/ui/ExternalLink';
import { BrandIcon } from '../components/ui/BrandIcon';
import { useModal } from '../components/modal/ModalProvider';
import { useViewers } from '../components/viewers/useViewers';
import { usePlaceholders, usePortfolio } from '../state/PortfolioContext';
import { resolveHref } from '../content';

const ICON = { link: ExtIcon, pdf: FileText, image: ImageIcon, video: Video, file: Download } as const;
/** Items shown per group before "All N items" opens the full list. */
const PREVIEW = 6;

function ItemRow({ item }: { item: AppendixItem }) {
  const { data } = usePortfolio();
  const { show } = usePlaceholders();
  const viewers = useViewers();
  const Icon = ICON[item.kind];
  const url = item.href ? resolveHref(item.href, data.meta) : '';
  const isGithub = url.startsWith('https://github.com');

  const inner = (
    <>
      <span className="apx-item__icon">{isGithub ? <BrandIcon kind="github" size={15} /> : <Icon size={15} />}</span>
      <span className="apx-item__text">
        <span className="apx-item__title">{item.title}</span>
        {item.description && <span className="apx-item__desc">{item.description}</span>}
      </span>
      <span className="apx-item__meta mono">
        {show && item.placeholder ? <Tag tone="sample">To add</Tag> : item.meta}
      </span>
    </>
  );

  if (!url) {
    return (
      <div className="apx-item is-empty" aria-disabled="true">
        {inner}
      </div>
    );
  }
  if (item.kind === 'link') {
    return (
      <ExternalLink href={url} label={item.title} className="apx-item">
        {inner}
      </ExternalLink>
    );
  }
  if (item.kind === 'file') {
    return (
      <a href={url} download className="apx-item">
        {inner}
      </a>
    );
  }
  const open = () => {
    if (item.kind === 'pdf') viewers.pdf(item.href, item.title);
    else viewers.media([{ id: item.id, kind: item.kind === 'video' ? 'video' : 'image', src: item.href, alt: item.title, caption: item.title }]);
  };
  return (
    <button type="button" className="apx-item" onClick={open}>
      {inner}
    </button>
  );
}

function GroupList({ group }: { group: AppendixGroup }) {
  const { visible } = usePlaceholders();
  return (
    <ul className="apx-list">
      {visible(group.items).map((item) => (
        <li key={item.id}>
          <ItemRow item={item} />
        </li>
      ))}
    </ul>
  );
}

export function AppendixSection() {
  const { data } = usePortfolio();
  const { visible } = usePlaceholders();
  const modal = useModal();
  const apx = data.appendix;

  return (
    <Section id="appendix" number={7} sectionKey="appendix" title={apx.title} lead={apx.lead}>
      <div className="row row--apx">
        {apx.groups.map((g) => {
          const items = visible(g.items);
          const more = items.length > PREVIEW;
          return (
            <article key={g.id} className="pane apx-group">
              <h3 className="answer__title">
                <span className="answer__letter mono">({g.letter})</span> {g.title}
              </h3>
              {g.note && <p className="caption">{g.note}</p>}
              <ul className="apx-list">
                {items.slice(0, more ? PREVIEW : items.length).map((item) => (
                  <li key={item.id}>
                    <ItemRow item={item} />
                  </li>
                ))}
              </ul>
              {more && (
                <button
                  type="button"
                  className="btn btn--ghost btn--sm apx-group__more"
                  onClick={() => modal.open({ title: g.title, kicker: `Appendix (${g.letter})`, size: 'md', render: () => <GroupList group={g} /> })}
                >
                  <List size={14} /> All {items.length} items
                </button>
              )}
            </article>
          );
        })}
      </div>
    </Section>
  );
}
