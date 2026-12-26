// Zoomable tree of the Dubins path families. Selecting a family grows its
// branch and moves the view toward it; the root returns to all families.

(function () {
  // [page, method]. No author names: each planner page lists its references.
  const FAMILIES = [
    ['3D and sphere', [
      ['parafoil-guidance', 'Parafoil terminal guidance'],
      ['hyperbolic-dubins', 'Dubins paths on the hyperbolic plane'],
      ['curvature-3d', 'Shortest 3D paths with a curvature bound'],
      ['sphere-reeds-shepp', 'Reeds–Shepp vehicle on a sphere'],
      ['csc-3d', '3D CSC paths (all solutions)'],
      ['airplane-wind', 'Dubins airplane in wind'],
      ['pitch-yaw-dubins', '3D path with pitch and yaw rate limits'],
      ['dubins-airplane', 'Dubins airplane with climb limit'],
      ['dubins-3d-curvature', '3D path with curvature and pitch limits'],
      ['chitsaz', 'Time-optimal Dubins airplane'],
      ['vana-owen', '3D paths for underwater vehicles'],
      ['glider-energy', 'Energy-optimal glider paths'],
      ['soaring-paths', 'Gliding with a quadratic glide polar'],
      ['engine-out-landing', 'Engine-out landing glide'],
      ['gliding-dubins', 'Gliding after loss of thrust'],
      ['dubins-sphere', 'Dubins vehicle on a sphere']]],
    ['Turning and speed', [
      ['heterogeneous-media', 'Dubins paths in heterogeneous media'],
      ['variable-speed', 'Time-optimal variable speed'],
      ['multiradius', 'Multiple turn radii'],
      ['multispeed', 'Multispeed motion model'],
      ['decaying-speed', 'Decaying speed, maximum kinetic energy'],
      ['asymmetric-dubins', 'Different left and right radii'],
      ['weighted-dubins', 'Weighted turn costs']]],
    ['Reverse and smoothness', [
      ['elastica', 'Euler elastica paths'],
      ['sharpness-continuous', 'Sharpness-continuous paths'],
      ['minimax-curvature', 'Curves of minimax curvature'],
      ['path-smoothing', 'Path smoothing with Bézier spirals'],
      ['reeds-shepp', 'Forward and reverse motion'],
      ['clothoid', 'Continuous curvature with clothoids']]],
    ['Goals and waypoints', [
      ['moving-goal-rendezvous', 'Speed-varying rendezvous with a moving target'],
      ['waypoint-gates', 'Lower bounds with Dubins gates'],
      ['forced-landing', 'Forced landing with free heading'],
      ['track-rendezvous', 'Rendezvous on a known track'],
      ['free-heading', 'Free final heading'],
      ['dubins-interval', 'Heading intervals'],
      ['three-point', 'Through three points'],
      ['path-to-circle', 'Shortest path to a circle'],
      ['path-to-line', 'Shortest path to a line'],
      ['polygon-exit', 'Minimum time to leave a polygon'],
      ['arc-to-arc', 'Shortest path from arc to arc'],
      ['point-sequence', 'Path through a sequence of points'],
      ['moving-circle', 'Shortest path to a moving circle'],
      ['moving-point', 'Rendezvous with a moving point'],
      ['racetrack-rendezvous', 'Rendezvous on a racetrack path'],
      ['range-fov', 'Range and field of view at the goal']]],
    ['Tours', [
      ['variable-speed-tsp', 'Variable-speed Dubins TSP'],
      ['dynamic-routing', 'Dynamic routing for a Dubins vehicle'],
      ['dubins-airplane-tsp', 'Dubins airplane inspection tour'],
      ['bezier-surveillance', 'Inspection tour with Bézier curves'],
      ['dubins-tsp', 'Dubins traveling salesman problem'],
      ['multi-tsp', 'Multi-vehicle Dubins TSP'],
      ['dtspn', 'TSP with neighborhoods'],
      ['orbiting-dtsp', 'Orbiting Dubins TSP'],
      ['orienteering', 'Dubins orienteering']]],
    ['Timing and length', [
      ['multi-rendezvous', 'Rendezvous of several vehicles'],
      ['dubins-coverage', 'Coverage of a region with holes'],
      ['field-coverage', 'Field coverage with headland turns'],
      ['car-like-mapf', 'Car-like multi-vehicle path finding'],
      ['simultaneous-arrival', 'Arrival timing: smooth, separated paths'],
      ['multi-coverage', 'Coverage with several vehicles'],
      ['cooperative-timing', 'Arrival timing: path lengthening'],
      ['prescribed-length', 'Paths of a prescribed length']]],
    ['Wind and obstacles', [
      ['maneuver-automaton', 'Maneuver automaton motion planning'],
      ['polygon-car', 'Shortest path to obstacles for a polygonal car'],
      ['moving-obstacles', 'Moving obstacles (Hamilton–Jacobi)'],
      ['convex-polygon', 'Path inside a convex polygon'],
      ['dubins-wind', 'Minimum time in uniform wind'],
      ['robust-dubins', 'Feasible paths under disturbances'],
      ['hybrid-theta', 'Integral constraints (Hybrid Theta*)'],
      ['obstacles', 'Sampling-based planning (RRT*)'],
      ['rrtx', 'Anytime replanning (RRTX)'],
      ['tangent-graph', 'Tangent graph among obstacles'],
      ['state-lattice', 'State lattice search']]],
  ];
  // Families and planners are shown in alphabetical order.
  FAMILIES.sort((a, b) => a[0].localeCompare(b[0]));
  FAMILIES.forEach(f => f[1].sort((a, b) => a[1].localeCompare(b[1])));

  const map = document.getElementById('family-map'), back = document.getElementById('map-back');
  const SVG = 'http://www.w3.org/2000/svg';
  const make = (tag, attrs, parent) => {
    const el = document.createElementNS(SVG, tag);
    Object.entries(attrs).forEach(([k, v]) => el.setAttribute(k, v));
    if (parent) parent.append(el);
    return el;
  };

  // The same tree as an indented list, on request and on narrow screens.
  const list = document.createElement('div'), toggle = document.createElement('button');
  list.className = 'fm-list';
  const rootItem = document.createElement('p');
  rootItem.className = 'fm-list-root';
  const rootLink = document.createElement('a');
  rootLink.href = 'dubins-2d.html';
  rootLink.textContent = 'Dubins car (2D)';
  rootItem.append('Root problem: ', rootLink);
  list.append(rootItem);
  FAMILIES.forEach(([name, leaves]) => {
    const d = document.createElement('details'), s = document.createElement('summary'), ul = document.createElement('ul');
    s.textContent = name + ' (' + leaves.length + ')';
    leaves.forEach(([page, method]) => {
      const li = document.createElement('li'), a = document.createElement('a');
      a.href = page + '.html'; a.textContent = method;
      li.append(a);
      ul.append(li);
    });
    d.open = true;
    d.append(s, ul);
    list.append(d);
  });
  map.after(list);
  const narrow = window.matchMedia('(max-width: 760px)').matches;
  toggle.type = 'button';
  toggle.className = 'btn secondary';
  toggle.hidden = narrow;
  back.before(toggle);
  function setList(on) {
    map.hidden = on;
    list.hidden = !on;
    toggle.textContent = on ? 'Back to the interactive map' : 'View as a list';
    if (on) back.hidden = true;
  }
  toggle.addEventListener('click', () => {
    const on = !map.hidden;
    history.replaceState(null, '', on ? '#list' : location.pathname);
    setList(on);
    if (!on) show(-1);
  });

  const svg = make('svg', { role: 'group', 'aria-label': 'Tree of Dubins path families' }, map);
  const links = make('g', {}, svg), nodes = make('g', {}, svg);
  const curve = (x1, y1, x2, y2) => 'M' + x1 + ' ' + y1 + ' C' + (x1 + 40) + ' ' + y1 + ' ' + (x2 - 40) + ' ' + y2 + ' ' + x2 + ' ' + y2;

  function box(x, y, w, h, lines, cls, action) {
    const g = make(typeof action === 'string' ? 'a' : 'g', { class: 'fm-node ' + cls }, nodes);
    if (typeof action === 'string') g.setAttribute('href', action);
    else {
      g.setAttribute('tabindex', '0'); g.setAttribute('role', 'button');
      g.addEventListener('click', action);
      g.addEventListener('keydown', (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); action(); } });
    }
    make('rect', { x, y: y - h / 2, width: w, height: h, rx: 10 }, g);
    lines.forEach((text, i) => {
      make('text', { x: x + w / 2, y: y + 6 + (i - (lines.length - 1) / 2) * 23, class: i ? 'fm-who' : '' }, g).textContent = text;
    });
    return g;
  }

  const GAP = 86, mid = (FAMILIES.length - 1) * GAP / 2;
  let open = -1, view = null, frame = 0;
  const families = FAMILIES.map(([name, leaves], i) => {
    const y = i * GAP;
    const trunk = make('path', { d: curve(170, mid, 230, y) }, links);
    const branch = make('g', { class: 'fm-branch' }, svg);
    leaves.forEach(([page, method], j) => {
      const ly = y + (j - (leaves.length - 1) / 2) * 70;
      make('path', { d: curve(480, y, 560, ly) }, branch);
      const g = box(560, ly, 430, 58, [method], 'fm-leaf', page + '.html');
      branch.append(g);
    });
    const node = box(230, y, 250, 56, [name], 'fm-family', () => show(open === i ? -1 : i));
    return { y, leaves, trunk, branch, node };
  });
  const root = box(0, mid, 170, 64, ['Dubins path', '2D car'], 'fm-root', 'dubins-2d.html');
  root.addEventListener('click', (e) => {
    if (open >= 0) { e.preventDefault(); show(-1); }
  });

  // Ease the viewBox from the current view to the target.
  function zoom(target) {
    cancelAnimationFrame(frame);
    if (!view) { view = target; svg.setAttribute('viewBox', view.join(' ')); return; }
    const from = view.slice(), t0 = performance.now();
    const step = (now) => {
      const u = Math.min((now - t0) / 650, 1), e = u * u * (3 - 2 * u);
      view = from.map((v, k) => v + e * (target[k] - v));
      svg.setAttribute('viewBox', view.join(' '));
      if (u < 1) frame = requestAnimationFrame(step);
    };
    frame = requestAnimationFrame(step);
  }

  function show(i) {
    open = i;
    families.forEach((f, k) => {
      f.branch.classList.toggle('fm-shown', k === i);
      f.node.classList.toggle('fm-open', k === i);
      f.trunk.classList.toggle('fm-open', k === i);
      f.node.classList.toggle('fm-dim', i >= 0 && k !== i);
      f.node.setAttribute('aria-expanded', k === i);
    });
    root.setAttribute('aria-label', i < 0 ? 'Dubins path: open the 2D Dubins car page' : 'Dubins path: zoom out to all families');
    back.hidden = i < 0;
    if (i < 0) { zoom([-60, -50, 600, 2 * mid + 100]); return; }
    const f = families[i], half = Math.max(f.leaves.length * 35 + 30, 210);
    const top = Math.min(f.y - half, mid - 50), bottom = Math.max(f.y + half, mid + 50);
    zoom([-10, top, 1010, bottom - top]);
  }

  back.addEventListener('click', () => show(-1));
  show(-1);
  setList(narrow || location.hash === '#list');
})();
