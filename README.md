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

### Biography, research interests, education, and contact

Edit `index.html`.

### Publications and research videos

Edit:

```text
assets/js/publications.js
```

- `window.PUBLICATIONS` contains the publication records.
- `links` may contain `project`, `paper`, `doi`, `video`, or `data`.
- `bibtex` powers the copyable BibTeX dialog.
- `window.RESEARCH_VIDEOS` controls the video cards.

Publication and video cards use YouTube thumbnail URLs where a paper video is available. Each entry also has a local SVG fallback in `assets/images/`.

### Hero animation

The band at the top of the page is drawn in 3D by `assets/js/foothold-3d.js` (three.js, self-hosted subset in `assets/vendor/three/`). The motion comes from `assets/js/foothold-sim.js`, which has no drawing code: it builds stepping stones of different heights, runs a small tree search over candidate footholds each time the front feet land, commits the first step of the best branch, and moves the body and legs along the committed footholds, so stance feet stay on the selected points. The renderer shows that same tree: explored branches in grey, rejected samples in red, the selected path in the accent colour. Robot dimensions, gait, and search settings are constants at the top of the sim file.

Append `?fh_t=3.2` to the URL to freeze a frame for screenshots. With "reduce motion" enabled, a still frame is shown. Browsers without WebGL or module support get the earlier 2D canvas version, `assets/js/foothold-hero.js`.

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
assets/js/publications.js          Publication and research-video data
assets/js/main.js                  Rendering, theme, navigation, and BibTeX dialog
assets/js/foothold-3d.js           3D foothold-planning animation at the top of the page
assets/js/foothold-sim.js          Terrain, tree search, and gait behind the animation
assets/js/foothold-hero.js         2D fallback of the animation
assets/vendor/three/               three.js subset used by the animation
assets/images/profile.jpg          Profile portrait
assets/images/*.svg                Local publication-image fallbacks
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
