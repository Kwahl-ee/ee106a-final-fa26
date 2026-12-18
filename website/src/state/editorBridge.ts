/**
 * The page talks to the (development-only) editor through this tiny bridge,
 * so page components never import editor code and the production bundle
 * never contains it.
 */
import { createContext, useContext } from 'react';
import type { SectionKey } from '../content/types';

export interface EditorActions {
  editSection: (key: SectionKey) => void;
}

export const EditorBridge = createContext<EditorActions | null>(null);

export function useEditorActions(): EditorActions | null {
  return useContext(EditorBridge);
}
