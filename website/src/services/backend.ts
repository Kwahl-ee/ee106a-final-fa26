/**
 * Storage and sign-in for editing, behind one interface.
 *
 * Today there are two situations:
 *  - Local dev server: content is saved to the project files by the
 *    development-only Vite plugin (dev/portfolio-editor-plugin.ts).
 *  - Published site: no backend is configured, so online editing is off and
 *    the admin sign-in form is shown disabled.
 *
 * To enable online editing later (e.g. Supabase): set VITE_SUPABASE_URL and
 * VITE_SUPABASE_ANON_KEY at build time, implement `signIn`/`save` with the
 * Supabase client, and protect the content table with row-level security so
 * only the admin's account can write. Never ship a service-role key or a
 * password check in this file: the browser can read everything here.
 */
import type { Portfolio } from '../content/types';

export interface EditingBackend {
  readonly kind: 'local-dev' | 'none' | 'remote';
  /** Human-readable status shown in the admin dialog. */
  readonly status: string;
  readonly canSignIn: boolean;
  signIn(email: string): Promise<void>;
  save(data: Portfolio): Promise<void>;
}

const remoteUrl = import.meta.env.VITE_SUPABASE_URL as string | undefined;

export const backend: EditingBackend = import.meta.env.DEV
  ? {
      kind: 'local-dev',
      status: 'Local development server: changes are saved to src/content/data.',
      canSignIn: false,
      signIn: async () => undefined,
      save: async () => undefined,
    }
  : remoteUrl
    ? {
        kind: 'remote',
        status: 'A backend URL is set, but the sign-in adapter has not been implemented yet.',
        canSignIn: false,
        signIn: async () => {
          throw new Error('Online editing is not implemented yet.');
        },
        save: async () => {
          throw new Error('Online editing is not implemented yet.');
        },
      }
    : {
        kind: 'none',
        status: 'Online editing is not configured for this site.',
        canSignIn: false,
        signIn: async () => {
          throw new Error('Online editing is not configured.');
        },
        save: async () => {
          throw new Error('Online editing is not configured.');
        },
      };
