import { ArrowUpRight } from 'lucide-react';
import { Section } from '../components/layout/Section';
import { AnswerTabs } from '../components/ui/Answers';
import { ArchitectureDiagram } from '../components/diagrams/ArchitectureDiagram';
import { Art } from '../components/media/Art';
import { usePortfolio } from '../state/PortfolioContext';
import { useViewers } from '../components/viewers/useViewers';

export function DesignSection() {
  const { data } = usePortfolio();
  const viewers = useViewers();
  const design = data.design;

  return (
    <Section id="design" number={2} sectionKey="design" title={design.title} lead={design.lead}>
      <div className="row row--design">
        <div className="pane pane--fit-xl">
          <AnswerTabs items={design.answers} />
        </div>
        <div className="pane">
          <ArchitectureDiagram arch={design.architecture} />
        </div>
        <div className="node-stack pane--fit-xl">
          {design.nodes.map((node) => (
            <button key={node.id} type="button" className="node-card" onClick={() => viewers.detail(node.detail, `package: ${node.pkg}`)}>
              <span className="node-card__thumb">
                <Art name={node.art} label={`${node.name} diagram`} />
              </span>
              <span className="node-card__body">
                <span className="node-card__name">
                  {node.name} <ArrowUpRight size={15} aria-hidden />
                </span>
                <span className="node-card__pkg mono">{node.pkg}</span>
                <span className="node-card__text">{node.oneLiner}</span>
              </span>
            </button>
          ))}
        </div>
      </div>
    </Section>
  );
}
