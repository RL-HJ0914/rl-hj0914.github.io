# Hyeongjun Kim - Academic Website

A responsive, no-build academic portfolio prepared for GitHub Pages. The site uses plain HTML, CSS, and JavaScript, so it can be deployed without a framework or package installation.

## Preview locally

From this directory, run:

```bash
python -m http.server 8000
```

Then open `http://localhost:8000` in a browser.

## Publish at `rl-hj0914.github.io`

1. Create a **public** GitHub repository named exactly `rl-hj0914.github.io`.
2. Upload every file and folder in this directory to the repository root.
3. In GitHub, open **Settings -> Pages**.
4. Select **Deploy from a branch**, then choose `main` and `/(root)`.
5. The site will appear at `https://rl-hj0914.github.io/` after deployment finishes.

A command-line workflow is included in `DEPLOYMENT.md`.

## Updating the website

GitHub Pages lets browsers keep files for ten minutes. After changing `styles.css`, `publications.js`, or `main.js`, change the `?v=` value after its name in `index.html` so visitors get the new file at once. Give a replaced picture or video a new file name for the same reason.

### Biography, research interests, education, and contact

Edit `index.html`.

### Publications

Edit:

```text
assets/js/publications.js
```

- `window.PUBLICATIONS` contains the publication records.
- `links` may contain `project`, `paper`, `doi`, `video`, or `data`.
- `bibtex` powers the copyable BibTeX dialog.
- The small picture beside each paper is its `image`; it links to `links.video` when there is one.
- `date` (`YYYY-MM-DD`) is optional. Papers are listed newest first; within a year, dated ones come before undated ones.
- A paper counts as first-author work, and is shown in the highlight colour (`--mark`), when my name is first in `authors`.

Publication pictures use YouTube thumbnail URLs where a paper video is available. Each entry also has a local SVG fallback in `assets/images/`.

### Robots and the project videos

The "Robots" section is written directly in `index.html`. The photos come from the RAI Lab robots page.

The Mini Cheetah video has a wide file and a portrait file for narrow screens (`assets/videos/`), each with a poster in `assets/images/`. It plays only while on screen, has a pause button, and does not start by itself when reduced motion is requested. If the panel layout changes, update the caption columns in `styles.css` (`.loop-video figcaption`).

The Raibo1 parkour and Raibo2 recovery videos work the same way, but both files of each are 16:9 (`.loop-frame.is-wide`) and load only when scrolled into view. Neither has sound. The parkour video is the original clip without its title card (from 1.77 s); the recovery video is 0:15 to 1:01 of its original.

To re-edit the Mini Cheetah video, run the scripts in `tools/recovery-video/` (needs ffmpeg, NumPy, and OpenCV) on the three original clips, which are not in this repository:

```bash
python panels.py CLIP_DIR WORK_DIR x    # real drop, roll; use y for pitch
python sim.py CLIP_DIR WORK_DIR         # simulated drops
python assemble.py WORK_DIR OUT_DIR wide     # or mobile
```

The YouTube project video (`.embed-video`) plays muted and looping while on screen, in the YouTube player. The still shows until it runs; with reduced motion it waits for a click. To add another, copy the block and change the video ID in `href`, `data-youtube`, and the image address; `data-end` (seconds, optional) restarts the video before a black ending.

### Hero animation

The "Research focus" band below the introduction is drawn in 3D by `assets/js/foothold-3d.js` (three.js, self-hosted subset in `assets/vendor/three/`). The motion comes from `assets/js/foothold-sim.js`, which has no drawing code:

- **Terrain.** Scattered stones of many kinds: rocks, stumps, narrow beams, thin plates on posts, ramps tilted along the travel direction (uphill and downhill), slabs banked sideways, tall pillars, thin walls, sunken blocks. Each is a convex polygon with a top plane. A hidden chain of reachable stones is laid first and clutter is added around it, so a way through always exists but has to be found.
- **Planning.** Each time the front feet land, a small tree search over candidate footholds runs (sampled children, beam-pruned, depth 4). Each foot finds its own support, so a foot pair can stand on two different stones. Candidates are rejected for gaps, height, slope, uneven feet, reach, or a blocked flight path. The chosen path is then checked pose by pose as it will be drawn (see "Contact check"); a step that fails is shown as rejected and the next best path is taken. The path planned so far always stays among the candidates, and a path that ends on the hidden route is preferred, so the robot does not run into a dead end. The first step of the best branch is committed.
- **Motion.** Real time, 2.5 m/s along the path. Hop height follows from the time in the air; the robot jumps higher only when something is in the way. The hips stay level while feet are planted, and the height change of a step happens in the air: late when dropping off an edge, early when climbing onto one.
- **Contact check.** Thigh and shank are covered with small balls placed along the link meshes (`THIGH_EDGE`, `SHANK_EDGE`). For each step on the chosen path every pose is worked out ahead, and the step is only used if no ball touches a stone and every planted foot stays in reach. The foot is a ball too: its centre rides one radius above the surface. If you change the leg meshes, update those point lists. The foot ball is the last point of the shank list, so a swinging foot also stays off the edge of a stone beside its path. A step is also turned down if it would make the body snap: `RISE_SPEED` limits how fast one end may rise or drop, `TURN_RATE` how fast the body may pitch.
- **Robot.** Raibo2: joint offsets and limits from its URDF, an analytic three-joint leg solution, and simplified link meshes in `assets/models/raibo2.json` (see the note in that folder). Stance feet stay exactly on the selected points.

The camera looks from the robot's right, 17° above level (`VIEW` in the renderer). Stones on the camera side of the route are kept below the sight line to the feet (`VIEW_TAN` in the sim), so change the two together.

The renderer shows that same tree: explored branches in grey, rejected samples in red, the selected path in the accent colour. Gait, limits, and search settings are constants at the top of the sim file.

Append `?fh_t=3.2` to the URL to freeze a frame for screenshots, and `?fh_debug=1` to write frame time and the drawn-versus-computed foot error to `data-fh-debug` on the root element. With "reduce motion" enabled, a still frame is shown. Browsers without WebGL or module support get the earlier 2D canvas version, `assets/js/foothold-hero.js`.

### Profile photo

Replace:

```text
assets/images/profile.jpg
```

Keep the same filename, or update the path in `index.html`.

### CV

The CV PDF is built from an HTML source:

```text
cv/cv.html                         CV content and layout (A4, one page)
cv/build.sh                        Prints it to assets/files/Hyeongjun_Kim_CV.pdf with headless Chrome
```

Edit `cv/cv.html`, run `cv/build.sh`, and commit both. The filename stays the same, so all CV links keep working.

## Main files

```text
index.html                         Main page and biographical content
404.html                           Custom not-found page
assets/css/styles.css              Visual system and responsive layout
assets/js/publications.js          Publication data
assets/js/main.js                  Rendering, theme, navigation, and BibTeX dialog
assets/js/foothold-3d.js           3D foothold-planning animation below the introduction
assets/js/foothold-sim.js          Terrain, tree search, and gait behind the animation
assets/js/foothold-hero.js         2D fallback of the animation
assets/vendor/three/               three.js subset used by the animation
assets/models/raibo2.json          Simplified Raibo2 link meshes for the animation
assets/images/profile.jpg          Profile portrait
assets/images/*.svg                Local publication-image fallbacks
assets/images/paper-*.jpg          Publication pictures taken from paper figures
assets/images/mini-cheetah.jpg     Robots section photos, with raibo1.jpg and raibo2.jpg
assets/videos/                     Mini Cheetah recovery loop (wide and portrait)
tools/recovery-video/              Scripts that edit the recovery loop
assets/files/Hyeongjun_Kim_CV.pdf  Curriculum vitae
.nojekyll                          Prevents Jekyll processing
```

## Content review checklist

Before public launch, verify:

- author spellings, equal-contribution marks, venues, pages, and DOI links
- YouTube video ownership and public visibility
- permission to use the profile photo and publication media
- whether both email addresses should remain public
- the citation count line in the Publications header (taken from Google Scholar, Dec. 2026)
- after graduation (Feb. 2027): title, education row, and the "graduating" note in `index.html`

## License

The source code may be customized for Hyeongjun Kim's personal academic website. Publication titles, author lists, figures, thumbnails, and linked media retain their respective owners' rights.
