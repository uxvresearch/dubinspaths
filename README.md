# Dubins Paths

An interactive reference for Dubins path planning — 2D and 3D
curvature-constrained shortest paths — with worked tutorials, live
visualizers, downloadable reference code, and links to the original
papers.

Live at **dubinspaths.com** (once DNS is configured — see below).

## Structure

- `index.html` — home, planner index
- `dubins-2d.html` — Dubins car (2D): tutorial, interactive visualizer, downloadable code, references
- `mindmap.html` — map of planned extensions (Reeds–Shepp, 3D variants, multi-vehicle, obstacles, ...)
- `css/style.css` — shared stylesheet
- `js/dubins-core.js` — shared Dubins path math (shortest-path solver + sampler), numerically verified against a Python reference implementation
- `js/dubins2d-app.js` — canvas visualizer for the 2D Dubins car page
- `code/dubins_2d.py` — the downloadable reference implementation (dependency-free)

Static site, no build step, no backend.

## Running locally

```
python3 -m http.server 8000
```

then open `http://localhost:8000`.

## Deploying (GitHub Pages)

1. Push this directory as the root of a public GitHub repo (or point
   Pages at this folder).
2. In the repo's Settings → Pages, set the source branch.
3. The `CNAME` file here already points Pages at `dubinspaths.com`.
4. At your domain registrar, point:
   - the apex (`dubinspaths.com`) A records at GitHub's IPs:
     `185.199.108.153`, `185.199.109.153`, `185.199.110.153`, `185.199.111.153`
   - `www` as a CNAME to `<your-github-username>.github.io`
5. Wait for DNS to propagate, then enable "Enforce HTTPS" in Pages settings.

## Adding a new planner page

Copy `dubins-2d.html` as a template: tutorial section, visualizer
section (reuse `js/dubins-core.js` where the math overlaps), download
section linking to a new file under `code/`, references section. Add
it to the nav `<select>` in every page's header and to `index.html`'s
planner grid.
