# GitHub Pages deployment

## Option A — GitHub website upload

1. Sign in to the `RL-HJ0914` GitHub account.
2. Create a new **public** repository called `rl-hj0914.github.io`.
3. Choose **Add file → Upload files**.
4. Upload the *contents* of this folder, not the enclosing folder itself.
5. Commit to `main`.
6. Open **Settings → Pages** and select `main` / `root` as the publishing source.

## Option B — Git command line

Create the empty repository on GitHub first, then run from the parent directory of this site:

```bash
git clone https://github.com/RL-HJ0914/rl-hj0914.github.io.git
cp -R hyeongjun-kim-academic-site/. rl-hj0914.github.io/
cd rl-hj0914.github.io
git add .
git commit -m "Launch academic website"
git push origin main
```

Then set GitHub Pages to `main` / `root` in repository settings.

## Updating later

After editing files:

```bash
git add .
git commit -m "Update publications and profile"
git push
```
