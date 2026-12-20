# three.js (custom subset)

`three.custom.min.js` is a tree-shaken build of [three.js](https://threejs.org) r187 (MIT, see `LICENSE`)
that contains only the classes used by `assets/js/foothold-3d.js`. The list is in `entry.js`.

To rebuild after changing `entry.js`:

```bash
npm pack three@0.187.0 && tar xzf three-0.187.0.tgz        # gives package/build/three.module.js
npx --yes esbuild@0.24.0 entry.js --bundle --minify --format=esm --target=es2020 \
  --legal-comments=none --outfile=three.custom.min.js
```

Keep the license comment at the top of the output file.
