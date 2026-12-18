/**
 * Administrator sign-in, as it appears on the published site. It stays
 * disabled until a real authentication backend is configured (see
 * services/backend.ts); there is deliberately no password check in the browser.
 */
import { Lock, Info } from 'lucide-react';
import { backend } from '../../services/backend';

export function AdminLogin() {
  const disabled = !backend.canSignIn;
  return (
    <form className="admin" onSubmit={(e) => e.preventDefault()} aria-describedby="admin-status">
      <p id="admin-status" className="admin__status">
        <Info size={15} aria-hidden /> {backend.status}
      </p>
      <label className="field">
        <span className="field__label">Email</span>
        <input type="email" autoComplete="username" disabled={disabled} placeholder="admin@example.com" />
      </label>
      <label className="field">
        <span className="field__label">Password</span>
        <input type="password" autoComplete="current-password" disabled={disabled} />
      </label>
      <button type="submit" className="btn btn--primary" disabled={disabled}>
        <Lock size={14} /> Sign in
      </button>
      <p className="caption">
        To edit content now, run the site locally (<code className="mono">npm run dev</code>) and use Developer Mode there.
      </p>
    </form>
  );
}
