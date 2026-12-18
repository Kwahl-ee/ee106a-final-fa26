/**
 * The small "Developer Mode" control under the header.
 *
 * On the local dev server it switches the editor on. On the published site it
 * opens the administrator sign-in, which stays disabled until a real
 * authentication backend exists (services/backend.ts).
 */
import { Code2 } from 'lucide-react';
import { usePortfolio } from '../../state/PortfolioContext';
import { useModal } from '../modal/ModalProvider';
import { AdminLogin } from './AdminLogin';

export function DevModeButton() {
  const { editor, setEditor } = usePortfolio();
  const modal = useModal();
  if (editor.enabled) return null;

  const onClick = () => {
    if (import.meta.env.DEV) setEditor({ enabled: true, preview: false });
    else modal.open({ title: 'Administrator sign-in', kicker: 'Developer Mode', size: 'sm', render: () => <AdminLogin /> });
  };

  return (
    <div className="devmode container">
      <button type="button" className="devmode__btn mono" onClick={onClick}>
        <Code2 size={13} aria-hidden /> Developer Mode
      </button>
    </div>
  );
}
