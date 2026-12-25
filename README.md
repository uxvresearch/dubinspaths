# Dubins Paths Encyclopedia

A reference for Dubins path planning (curvature-constrained shortest paths) with tutorials, interactive visualizations, Python code, and references.

Website: https://dubinspaths.com

## Structure

- `index.html`: scope, interactive visualization, and planner index
- `dubins-2d.html`: Dubins car (2D)
- `dubins-wind.html`: convected Dubins (uniform wind)
- `reeds-shepp.html`: Reeds-Shepp car (2D)
- `robust-dubins.html`: robust Dubins (bounded disturbance)
- `multiradius.html`: multi-radius Dubins (2D)
- `chitsaz.html`: time-optimal Dubins airplane (3D)
- `dubins-sphere.html`: Dubins paths on a sphere
- `variable-speed.html`: variable-speed Dubins (2D)
- `decaying-speed.html`: decaying-speed Dubins (2D)
- `dubins-airplane.html`: Dubins airplane, Owen et al. (3D)
- `dubins-3d-curvature.html`: curvature and pitch constrained paths (3D)
- `clothoid.html`: continuous-curvature paths (2D)
- `dubins-tsp.html`: Dubins TSP
- `orbiting-dtsp.html`: orbiting Dubins TSP
- `obstacles.html`: paths among obstacles
- `cooperative-timing.html`: simultaneous arrival
- `vana-owen.html`: 3D paths (Vana-Owen)
- `implementations.html`: implementations in planning software
- `mindmap.html`: planned extensions
- `js/`: path computations and visualizations
- `code/`: downloadable Python code
- `css/style.css`: stylesheet

The website is static and requires no build step.

## Running locally

```
python3 -m http.server 8000
```

Then open `http://localhost:8000`.
