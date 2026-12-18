import { lazy, Suspense, useEffect, type ReactNode } from 'react';
import { PortfolioProvider } from './state/PortfolioContext';
import { ModalProvider } from './components/modal/ModalProvider';
import { Header } from './components/layout/Header';
import { Footer } from './components/layout/Footer';
import { DevModeButton } from './components/layout/DevModeButton';
import { IntroSection } from './sections/IntroSection';
import { DesignSection } from './sections/DesignSection';
import { ImplementationSection } from './sections/ImplementationSection';
import { ResultsSection } from './sections/ResultsSection';
import { ConclusionSection } from './sections/ConclusionSection';
import { TeamSection } from './sections/TeamSection';
import { AppendixSection } from './sections/AppendixSection';

/**
 * The editor exists only in the dev server. `import.meta.env.DEV` is a
 * build-time constant, so in `npm run build` this branch is removed and the
 * editor chunk is never emitted.
 */
const EditorRoot = import.meta.env.DEV ? lazy(() => import('./editor/EditorRoot')) : null;

function WithEditor({ children }: { children: ReactNode }) {
  if (!EditorRoot) return <>{children}</>;
  return (
    <Suspense fallback={children}>
      <EditorRoot>{children}</EditorRoot>
    </Suspense>
  );
}

function useHashOnLoad() {
  // Jump to #section after the first paint (fonts and images shift layout).
  useEffect(() => {
    const id = decodeURIComponent(window.location.hash.slice(1));
    if (!id) return;
    const t = window.setTimeout(() => document.getElementById(id)?.scrollIntoView({ block: 'start' }), 120);
    return () => window.clearTimeout(t);
  }, []);
}

export function App() {
  useHashOnLoad();
  return (
    <PortfolioProvider>
      <ModalProvider>
        <WithEditor>
          <a className="skip-link" href="#main">
            Skip to content
          </a>
          <Header />
          <DevModeButton />
          <main id="main">
            <IntroSection />
            <DesignSection />
            <ImplementationSection />
            <ResultsSection />
            <ConclusionSection />
            <TeamSection />
            <AppendixSection />
          </main>
          <Footer />
        </WithEditor>
      </ModalProvider>
    </PortfolioProvider>
  );
}
