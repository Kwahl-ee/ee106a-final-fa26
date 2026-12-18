/// <reference types="vite/client" />

interface ImportMetaEnv {
  /** Set only when an online editing backend exists; see src/services/backend.ts. */
  readonly VITE_SUPABASE_URL?: string;
  readonly VITE_SUPABASE_ANON_KEY?: string;
}
