import { ArrowUpRight } from 'lucide-react';
import type { TeamMember } from '../content/types';
import { Section } from '../components/layout/Section';
import { Art } from '../components/media/Art';
import { MediaFrame } from '../components/media/MediaFrame';
import { BrandIcon } from '../components/ui/BrandIcon';
import { ExternalLink } from '../components/ui/ExternalLink';
import { Tag } from '../components/ui/Tag';
import { useModal } from '../components/modal/ModalProvider';
import { usePlaceholders, usePortfolio } from '../state/PortfolioContext';
import { assetUrl } from '../content';

function Portrait({ member }: { member: TeamMember }) {
  if (member.photo.src) {
    return (
      <img
        src={assetUrl(member.photo.src)}
        alt={member.photo.alt}
        loading="lazy"
        className="media__img media__img--cover"
        style={{ objectPosition: `${member.photo.focalX ?? 50}% ${member.photo.focalY ?? 35}%` }}
      />
    );
  }
  return (
    <div className="media__art">
      <Art name="portrait" label={member.photo.alt} />
    </div>
  );
}

function MemberDetail({ member }: { member: TeamMember }) {
  const { show, visible } = usePlaceholders();
  return (
    <div className="member">
      <div className="member__photo">
        <MediaFrame media={member.photo} ratio="4 / 5" expandable={Boolean(member.photo.src)} />
      </div>
      <div className="member__body">
        <p className="member__role mono">{member.role}</p>
        <p>{member.bio}</p>
        <h3 className="detail__heading">
          Contributions {show && member.contributionsDraft && <Tag tone="draft">Draft</Tag>}
        </h3>
        <ul className="bullets">
          {member.contributions.map((c, i) => (
            <li key={i}>{c}</li>
          ))}
        </ul>
        <div className="member__links">
          {visible(member.links).map((l) =>
            l.href ? (
              <ExternalLink key={l.id} href={l.href} label={`${member.name} on ${l.label}`} className="btn btn--ghost btn--sm">
                <BrandIcon kind={l.kind} size={14} /> {l.label}
              </ExternalLink>
            ) : (
              <span key={l.id} className="btn btn--ghost btn--sm is-disabled" aria-disabled="true" title="Link not added yet">
                <BrandIcon kind={l.kind} size={14} /> {l.label}
              </span>
            ),
          )}
        </div>
      </div>
    </div>
  );
}

export function TeamSection() {
  const { data } = usePortfolio();
  const modal = useModal();
  const team = data.team;

  return (
    <Section id="team" number={6} sectionKey="team" title={team.title} lead={team.lead}>
      <ul className="grid-team">
        {team.members.map((m) => (
          <li key={m.id}>
            <button
              type="button"
              className="member-card"
              onClick={() => modal.open({ title: m.name, kicker: 'Team', size: 'md', render: () => <MemberDetail member={m} /> })}
            >
              <span className="member-card__photo">
                <Portrait member={m} />
              </span>
              <span className="member-card__name">
                {m.name} <ArrowUpRight size={14} aria-hidden />
              </span>
              <span className="member-card__role mono">{m.role}</span>
            </button>
          </li>
        ))}
      </ul>
    </Section>
  );
}
