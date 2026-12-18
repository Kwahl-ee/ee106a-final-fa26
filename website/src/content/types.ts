/**
 * Shape of every content file in ./data. Components only read these types,
 * so the words, images and links can change without touching layout code.
 *
 * Conventions used throughout:
 *  - `id` is a stable, unique, kebab-case identifier. Never reuse one.
 *  - Asset paths are relative to /public, e.g. "assets/results/photo.jpg".
 *  - `placeholder: true` marks sample content. Set `showPlaceholders` to false
 *    in meta.json and every placeholder entry disappears from the page.
 *  - `draft: true` marks real-but-unconfirmed text; it shows a small "Draft"
 *    tag while placeholders are shown.
 */

/** Keys of the built-in SVG illustrations used for placeholders and thumbnails. */
export type ArtKey =
  | 'arm'
  | 'gripper'
  | 'camera'
  | 'cup'
  | 'shaker'
  | 'spoon'
  | 'vision'
  | 'planning'
  | 'execution'
  | 'portrait'
  | 'video'
  | 'document'
  | 'chart';

export interface Media {
  id: string;
  /** image/gif: <img>; video: <video>; youtube: embedded player; art: built-in SVG. */
  kind: 'image' | 'gif' | 'video' | 'youtube' | 'art';
  src?: string;
  /** Poster frame for videos, or the still shown before a GIF is opened. */
  poster?: string;
  /** For kind "youtube": the video id (the part after v=). */
  youtubeId?: string;
  /** For kind "art", or the illustration to show while src is empty. */
  art?: ArtKey;
  alt: string;
  caption?: string;
  /** Crop focus in percent (0-100). 50/50 is the middle. */
  focalX?: number;
  focalY?: number;
  /** cover crops to fill the frame, contain shows the whole image. */
  fit?: 'cover' | 'contain';
  placeholder?: boolean;
  draft?: boolean;
}

/** One answered report question, e.g. (a) "End goal". */
export interface Answer {
  id: string;
  /** The letter of the report question it answers: "a", "b", ... */
  letter: string;
  title: string;
  paragraphs?: string[];
  bullets?: string[];
  draft?: boolean;
  placeholder?: boolean;
}

export interface Formula {
  id: string;
  label: string;
  /** Plain-text math, rendered in the monospace face. Use Unicode (θ, ≤, ², √). */
  expr: string;
  note?: string;
}

/** Rich content for a modal: used by diagram blocks, steps and node cards. */
export interface DetailSection {
  id: string;
  heading: string;
  paragraphs?: string[];
  bullets?: string[];
  formulas?: Formula[];
  code?: string;
  media?: Media;
  /** "pipeline" renders a vertical block diagram from these entries. */
  pipeline?: { id: string; title: string; text?: string }[];
  table?: { columns: string[]; rows: string[][] };
}

export interface Detail {
  title: string;
  subtitle?: string;
  summary?: string;
  sections: DetailSection[];
  files?: string[];
}

export interface LinkItem {
  id: string;
  kind: 'github' | 'linkedin' | 'website' | 'youtube' | 'docs';
  label: string;
  href: string;
  placeholder?: boolean;
}

/* ------------------------------------------------------------------ files */

export interface MetaContent {
  siteTitle: string;
  courseLine: string;
  /** false hides every entry marked placeholder: true. */
  showPlaceholders: boolean;
  repoUrl: string;
  repoBranch: string;
  footer: string;
  lastUpdated: string;
}

export interface RequirementRow {
  id: string;
  requirement: string;
  kind: 'Core' | 'Reach';
  target: string;
  approach: string;
  status: 'Met' | 'Partial' | 'Not met' | 'Not attempted';
}

export interface IntroContent {
  title: string;
  lead: string;
  answers: Answer[];
  requirements: {
    title: string;
    caption: string;
    /** Shown as a tag while the chart is a stand-in for the final PDF. */
    sampleLabel?: string;
    rows: RequirementRow[];
    /** Full-resolution PDF opened in the viewer. */
    pdf: string;
    pdfIsSample?: boolean;
  };
  demo: Media;
  /** Short spec lines shown under the demo. */
  facts: { id: string; label: string; value: string }[];
}

export interface ArchBlock {
  id: string;
  title: string;
  subtitle?: string;
  role: 'ours' | 'external' | 'data';
  detail: Detail;
}

export interface ArchColumn {
  id: string;
  title: string;
  blocks: ArchBlock[];
}

/**
 * An interface "bubble": one row of the diagram, drawn as an arrow from
 * column `from` to column `to` (0-based column indexes).
 */
export interface ArchLink {
  id: string;
  from: number;
  to: number;
  label: string;
  kind: 'topic' | 'action' | 'service' | 'tf' | 'data';
  /** true draws arrowheads at both ends (request and answer). */
  twoWay?: boolean;
  detail: Detail;
}

export interface NodeCard {
  id: string;
  name: string;
  pkg: string;
  art: ArtKey;
  oneLiner: string;
  detail: Detail;
}

export interface DesignContent {
  title: string;
  lead: string;
  answers: Answer[];
  architecture: {
    title: string;
    caption: string;
    columns: ArchColumn[];
    links: ArchLink[];
    fullGraph?: Media;
  };
  nodes: NodeCard[];
}

export interface ProcessStep {
  id: string;
  number: number;
  title: string;
  short: string;
  detail: Detail;
}

export interface Part {
  id: string;
  name: string;
  qty: string;
  role: string;
}

export interface ImplementationContent {
  title: string;
  lead: string;
  answers: Answer[];
  parts: Part[];
  process: { title: string; caption: string; steps: ProcessStep[]; overview?: Media };
  hardware: {
    title: string;
    caption: string;
    /** Leave src empty to show the built-in schematic. */
    image: Media;
    callouts: { id: string; label: string; text: string }[];
  };
}

export interface Stat {
  id: string;
  value: string;
  label: string;
  note?: string;
  draft?: boolean;
  placeholder?: boolean;
}

export interface ResultsContent {
  title: string;
  lead: string;
  answers: Answer[];
  stats: Stat[];
  gallery: Media[];
  runRecord: {
    title: string;
    caption: string;
    /** JSON produced by `npm run make:data` from the run's wrist.csv/events.jsonl. */
    data: string;
  };
}

export interface ConclusionColumn {
  id: string;
  letter: string;
  title: string;
  paragraphs?: string[];
  bullets?: string[];
  draft?: boolean;
}

export interface ConclusionContent {
  title: string;
  lead: string;
  columns: ConclusionColumn[];
}

export interface TeamMember {
  id: string;
  name: string;
  role: string;
  photo: Media;
  bio: string;
  contributions: string[];
  /** true while contributions still need to be written or confirmed. */
  contributionsDraft?: boolean;
  links: LinkItem[];
}

export interface TeamContent {
  title: string;
  lead: string;
  members: TeamMember[];
}

export interface AppendixItem {
  id: string;
  title: string;
  description?: string;
  /** link: external page (confirm modal). pdf/image/video: opens a viewer. file: plain download. */
  kind: 'link' | 'pdf' | 'image' | 'video' | 'file';
  href: string;
  meta?: string;
  placeholder?: boolean;
}

export interface AppendixGroup {
  id: string;
  letter: string;
  title: string;
  note?: string;
  items: AppendixItem[];
}

export interface AppendixContent {
  title: string;
  lead: string;
  groups: AppendixGroup[];
}

export interface Portfolio {
  meta: MetaContent;
  intro: IntroContent;
  design: DesignContent;
  implementation: ImplementationContent;
  results: ResultsContent;
  conclusion: ConclusionContent;
  team: TeamContent;
  appendix: AppendixContent;
}

export type SectionKey = keyof Portfolio;
