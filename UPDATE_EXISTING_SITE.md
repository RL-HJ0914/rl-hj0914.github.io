# Updating the existing GitHub Pages site

This package is a full replacement for the earlier version of the website.

## Easiest method in the GitHub website

1. Open the `RL-HJ0914/rl-hj0914.github.io` repository.
2. Delete the old website files and folders, while keeping the repository itself.
3. Extract the revised ZIP on your computer.
4. Upload the *contents* of the extracted folder to the repository root. The repository root should show `index.html`, `.nojekyll`, `assets/`, and the other files directly.
5. Commit the changes to `main` with a message such as `Remove featured publications section`.
6. Open the Actions tab and wait for `pages build and deployment` to finish.
7. Hard-refresh the live page after deployment.

## Safer command-line method

From a local clone of the repository:

```bash
git pull
# Copy the contents of this revised package into the repository and allow replacement.
git add -A
git commit -m "Remove featured publications section"
git push origin main
```

`git add -A` is important because it records both new files and files removed from the previous design.

## Files most relevant to this revision

```text
index.html                         Academic biography, education, honors, contact
assets/css/styles.css              Simplified visual system and responsive layout
assets/js/publications.js          Six CV publications and RAI Lab research videos
assets/js/main.js                  Publication/video rendering and thumbnail fallback
assets/files/Hyeongjun_Kim_CV.pdf  Attached one-page CV
```

GitHub Pages settings should remain:

```text
Source: Deploy from a branch
Branch: main
Folder: /(root)
```
