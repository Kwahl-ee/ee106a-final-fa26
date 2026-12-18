# Project website: Robotic Bartending with the UR7e

The EECS C106A final-project site. It is one page with the seven report
sections: Introduction, Design, Implementation, Results, Conclusion, Team and
Appendix. It is built with React, TypeScript and Vite, and it is static, so it
runs on GitHub Pages with no server.

All the words, images and links live in JSON files under
`src/content/data/`. Layout code only reads them, so you can change the
content without touching components. The easiest way to change it is
**Developer Mode** on the local dev server.

## Contents

- [Install and run](#install-and-run)
- [Developer Mode](#developer-mode)
- [Editing content by hand](#editing-content-by-hand)
- [Adding images, videos and documents](#adding-images-videos-and-documents)
- [Placeholders and what is still missing](#placeholders-and-what-is-still-missing)
- [Theme](#theme)
- [Build and deploy to GitHub Pages](#build-and-deploy-to-github-pages)
- [Online editing later (admin sign-in)](#online-editing-later-admin-sign-in)
- [Layout of the code](#layout-of-the-code)

## Install and run

You need Node.js 18 or newer.

```bash
cd website
npm install
npm run dev          # http://localhost:5173
```

| Command | Does |
| --- | --- |
| `npm run dev` | Dev server with Developer Mode, on localhost only |
| `npm run typecheck` | TypeScript check, no output files |
| `npm run build` | Typecheck, then build the static site into `dist/` |
| `npm run preview` | Serve `dist/` locally, exactly as it will be published |
| `npm run make:data -- <run folder>` | Turn a `run_logger` record into the JSON the Results plot reads |
| `npm run make:sample-pdf` | Rebuild the sample requirements PDF from `intro.json` |

To restart the dev server, stop it with `Ctrl+C` and run `npm run dev` again.
Saved edits are in the JSON files, so they are still there after a restart.

## Developer Mode

Developer Mode is a local editor. It exists only on the dev server. The
production build has no editor code, no save endpoints and no upload
endpoints.

1. Run `npm run dev` and open http://localhost:5173.
2. Click **Developer Mode**, top right under the header. A bar appears at the
   bottom of the page, and each section title gets a pencil button.
3. Click a pencil to edit that section. The page behind the form updates as
   you type. For lists you can:
   - **Add** a new entry, which copies the shape of the last one.
   - **Duplicate** an entry; its ids are made new.
   - **Remove** an entry.
   - Move an entry up or down.

   Fields that hold a file have an **Upload** button.
4. Use the buttons in the bar:

| Button | Does |
| --- | --- |
| Save | Writes the changed sections to `src/content/data/*.json` |
| Discard | Throws away everything since the last save |
| Preview | Hides the edit buttons, to show the page as visitors will see it |
| Site | Edits `meta.json`: title, repository link, placeholders switch |
| Check | Looks for duplicate ids, bad paths and missing files |
| Export | Downloads all content as one JSON file, as a backup |
| Import | Loads such a file into the draft; review it, then Save |
| Exit | Leaves Developer Mode |

The browser warns you if you close the tab with unsaved changes.

How saving works: the Vite plugin in `dev/portfolio-editor-plugin.ts` serves
`POST /__portfolio/save` and `POST /__portfolio/upload`, during `npm run dev`
only. It applies these limits:

- **Who can call it.** It accepts only requests from your own machine
  (loopback address and `localhost` Host header) that also carry the
  `X-Portfolio-Editor` header.
- **Where it writes.** It writes only to the eight content files and to the
  folders under `public/assets/`.
- **What it accepts:**

  | Files | Limit |
  | --- | --- |
  | png, jpg, webp | 15 MB |
  | gif | 30 MB |
  | mp4, webm | 150 MB |
  | pdf | 40 MB |
  | SVG | Refused |

- **Names.** It cleans file names and never overwrites a file; a duplicate
  name gets `-2`.

Commit the JSON and the assets after saving. The editor does not commit for
you.

## Editing content by hand

Each section is one file in `src/content/data/`:

| File | Section |
| --- | --- |
| `meta.json` | Site title, course line, repository URL and branch, footer, `showPlaceholders` |
| `intro.json` | (a) to (c) answers, requirements chart, demo GIF or video, spec lines |
| `design.json` | (a) to (d) answers, the architecture diagram, the three node cards |
| `implementation.json` | (a) to (d) answers, parts list, the 7-step run cycle, hardware setup |
| `results.json` | Answers, the four numbers, the media gallery, the run-record plot |
| `conclusion.json` | The three columns |
| `team.json` | Members, bios, contributions, links |
| `appendix.json` | Groups (a) to (d) of links and files |

The shape of every file is in `src/content/types.ts`, with comments. The rules:

- **`id`.** Every `id` must be unique across the site and written in lowercase
  letters, digits and dashes. Never reuse one.
- **File paths.** Paths are relative to `public/`, for example
  `assets/results/photo.jpg`.
- **Link prefixes in `href`:**

  | Prefix | Opens |
  | --- | --- |
  | `repo:src/...` | A file in the GitHub repository, on the branch in `meta.json` |
  | `repo-tree:src/...` | A folder in the repository |
  | `https://...` | That site, after a confirmation box |

- **Detail popups.** Every diagram block, interface bubble, step and node card
  opens a `detail` popup. A detail has `sections`, and each section can hold:
  - `paragraphs`
  - `bullets`
  - `formulas` (plain-text math, such as `θ_out = 90° − 9°`)
  - `pipeline` (a vertical block diagram)
  - `table`
  - `code`
  - `media`

  `files` lists source files to link.
- **Architecture diagram.** To add a block, append it to a column's `blocks`
  in `design.json`. To add an interface, append it to `links` with the column
  indexes `from` and `to`, counting from 0. Set `twoWay: true` for a
  request-and-answer link.

## Adding images, videos and documents

- **Image or GIF.** In Developer Mode, click **Upload** next to a `src` field.
  By hand, copy the file into `public/assets/<section>/` and set
  `"kind": "image"` (or `"gif"`) and `"src"`.
  - `focalX` and `focalY` (0 to 100) choose which part stays visible when the
    frame crops.
  - `"fit": "contain"` shows the whole image instead of cropping.
- **Video file.** Use `"kind": "video"` with `src` set to an mp4 or webm file,
  and optionally a `poster` image. Keep videos small: GitHub Pages is not a
  video host.
- **YouTube video.** This is the best choice for the full run.
  1. Upload the video to YouTube as unlisted or public.
  2. Set `"kind": "youtube"` and `"youtubeId"` to the 11 characters after
     `v=` in its URL.

  The player uses `youtube-nocookie.com`.
- **PDF.** Upload it, or copy it into `public/assets/documents/`. It opens in
  the built-in viewer, which can zoom and download. In the Appendix, use
  `"kind": "pdf"`.
- **New run record.** To plot a new run:
  1. Copy the `run_logger` folder (it holds `wrist.csv` and `events.jsonl`)
     into `public/assets/appendix/`.
  2. Run `npm run make:data -- public/assets/appendix/<folder>`.
  3. Point `results.json` `runRecord.data` at the new `run.json`.

## Placeholders and what is still missing

Entries marked `"placeholder": true` are stand-ins. They show a dashed
**Sample** or **To add** tag. Entries marked `"draft": true` are real but not
yet confirmed, and show **Draft**.

To hide every placeholder at once, set `"showPlaceholders": false` in
`meta.json` (or in Developer Mode under **Site**). Do this before
publishing the final version.

Still to provide:

| What | Where it goes |
| --- | --- |
| Full-run video (YouTube id or mp4). **Required for grading** | `results.json` gallery item `gal-run-video` and `intro.json` `demo` |
| Final requirements chart PDF | `intro.json` `requirements.pdf`; then remove `sampleLabel` |
| Hardware photo | `implementation.json` `hardware.image.src`. The built-in schematic shows while it is empty |
| Pour and stir photos | `results.json`, the two `art` placeholders |
| Headshots, LinkedIn and GitHub links | `team.json` |
| Kevin's and Jonathan's contributions | `team.json`. Nathan's and Elise's were drafted from git history; confirm them |
| Slides PDF or link, gripper datasheet | `appendix.json` placeholders |

The site never shows invented results. Every number on it comes from the code,
the run record of 2026-12-09, the final presentation or the proposal.

## Theme

Every color, font, size, radius, width and timing is a CSS variable in
`src/styles/theme.css`. Change it there and the whole site follows. For
example:

- `--accent` is the highlight blue.
- `--content-max` is the page width.
- `--header-h` is the header height.

Motion turns itself off for visitors who ask for reduced motion.

## Build and deploy to GitHub Pages

```bash
npm run build      # output in website/dist
npm run preview    # check it at http://localhost:4173
```

The build uses relative paths (`base: './'`), so it works at
`https://<user>.github.io/<repo>/` with no changes.

The workflow is in `.github/workflows/deploy-website.yml`. It **only runs when
started by hand**, so pushing never publishes anything. To publish:

1. Push the `website/` folder and the workflow to GitHub.
2. Go to Repository **Settings > Pages > Source** and choose **GitHub
   Actions**.
3. Go to **Actions > Deploy website > Run workflow**.

The site URL appears in the workflow summary.

## Online editing later (admin sign-in)

On the published site, the **Developer Mode** button opens an administrator
sign-in form. The form is disabled, because a static site cannot keep a secret:

- There is deliberately no password check in the browser.
- There are no keys in the code.

`src/services/backend.ts` is where a real backend would plug in. To add one,
for example Supabase:

1. Create the project and a content table with row-level security, so that
   only your account can write.
2. Set `VITE_SUPABASE_URL` and `VITE_SUPABASE_ANON_KEY` at build time. These
   are public keys by design.
3. Implement `signIn` and `save` in `backend.ts` with the Supabase client.

Never put a service-role key or a password in this project.

## Layout of the code

```
website/
├── dev/portfolio-editor-plugin.ts   dev-only save/upload endpoints
├── public/assets/                   images, GIFs, PDFs, run data (by section)
├── scripts/                         make-run-data, make-sample-pdf
└── src/
    ├── content/data/*.json          all site content
    ├── content/types.ts             content schema
    ├── sections/                    one component per report section
    ├── components/                  modal system, viewers, diagrams, media, UI
    ├── editor/                      Developer Mode (dev server only)
    ├── services/backend.ts          future online editing
    ├── state/                       content state and editor bridge
    └── styles/theme.css             design tokens
```
