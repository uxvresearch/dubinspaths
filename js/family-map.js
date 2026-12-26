// Zoomable tree of the Dubins path families. Selecting a family grows its
// branch and moves the view toward it; the root returns to all families.

(function () {
  // [page, method, authors and year of the reference on that page]
  const FAMILIES = [
    ['3D and sphere', [
      ['sphere-reeds-shepp', 'Reeds–Shepp vehicle on a sphere', 'Li et al., 2025'],
      ['csc-3d', '3D CSC paths (all solutions)', 'Baez, Navkar, and Becker, 2024'],
      ['airplane-wind', 'Dubins airplane in wind', 'Schopferer, 2026'],
      ['pitch-yaw-dubins', '3D path with pitch and yaw rate limits', 'Kumar et al., 2026'],
      ['dubins-airplane', 'Dubins airplane with climb limit', 'Owen, Beard, and McLain, 2015'],
      ['dubins-3d-curvature', '3D path with curvature and pitch limits', 'Váňa et al., 2020'],
      ['chitsaz', 'Time-optimal Dubins airplane', 'Chitsaz and LaValle, 2007'],
      ['vana-owen', '3D paths for underwater vehicles', 'Moll, 2024'],
      ['glider-energy', 'Energy-optimal glider paths', 'Wolek, Cliff, and Woolsey, 2016'],
      ['soaring-paths', 'Gliding with a quadratic glide polar', 'Wolek and Woolsey, 2016'],
      ['engine-out-landing', 'Engine-out landing glide', 'Segal, Bar-Gill, and Shimkin, 2023'],
      ['gliding-dubins', 'Gliding after loss of thrust', 'Atkins et al., 2006'],
      ['dubins-sphere', 'Dubins vehicle on a sphere', 'Kumar et al., 2025']]],
    ['Turning and speed', [
      ['homotopy-classes', 'Homotopy classes of paths', 'Ayala and Rubinstein, 2016'],
      ['variable-speed', 'Time-optimal variable speed', 'Wolek, Cliff, and Woolsey, 2016'],
      ['multiradius', 'Multiple turn radii', 'Kučerová et al., 2020'],
      ['multispeed', 'Multispeed motion model', 'Wilson et al., 2025'],
      ['decaying-speed', 'Decaying speed, maximum kinetic energy', 'Wolek et al., 2025'],
      ['asymmetric-dubins', 'Different left and right radii', 'Bakolas and Tsiotras, 2011'],
      ['weighted-dubins', 'Weighted turn costs', 'Kumar et al., 2023']]],
    ['Reverse and smoothness', [
      ['path-smoothing', 'Path smoothing with Bézier spirals', 'Yang and Sukkarieh, 2010'],
      ['reeds-shepp', 'Forward and reverse motion', 'Reeds and Shepp, 1990'],
      ['clothoid', 'Continuous curvature with clothoids', 'Fraichard and Scheuer, 2004']]],
    ['Goals and waypoints', [
      ['track-rendezvous', 'Rendezvous on a known track', 'Zheng et al., 2021'],
      ['free-heading', 'Free final heading', 'Bui et al., 1994'],
      ['dubins-interval', 'Heading intervals', 'Váňa and Faigl, 2018'],
      ['three-point', 'Through three points', 'Chen and Shima, 2019'],
      ['path-to-circle', 'Shortest path to a circle', 'Manyam et al., 2019'],
      ['path-to-line', 'Shortest path to a line', 'Hota and Ghose, 2009'],
      ['polygon-exit', 'Minimum time to leave a polygon', 'Weintraub et al., 2025'],
      ['arc-to-arc', 'Shortest path from arc to arc', 'Manyam and Casbeer, 2023'],
      ['point-sequence', 'Path through a sequence of points', 'Manyam et al., 2017'],
      ['moving-circle', 'Shortest path to a moving circle', 'Manyam et al., 2025'],
      ['moving-point', 'Rendezvous with a moving point', 'Manyam et al., 2019'],
      ['racetrack-rendezvous', 'Rendezvous on a racetrack path', 'Manyam and Casbeer, 2020'],
      ['range-fov', 'Range and field of view at the goal', 'Manyam et al., 2025']]],
    ['Tours', [
      ['dubins-tsp', 'Dubins traveling salesman problem', 'Le Ny et al., 2012'],
      ['multi-tsp', 'Multi-vehicle Dubins TSP', 'Nayak and Rathinam, 2023'],
      ['dtspn', 'TSP with neighborhoods', 'Isaacs and Hespanha, 2013'],
      ['orbiting-dtsp', 'Orbiting Dubins TSP', 'Wolek et al., 2021'],
      ['orienteering', 'Dubins orienteering', 'Pěnička et al., 2017']]],
    ['Timing and length', [
      ['field-coverage', 'Field coverage with headland turns', 'Mier, Valente, and de Bruin, 2023'],
      ['car-like-mapf', 'Car-like multi-vehicle path finding', 'Wen, Liu, and Li, 2022'],
      ['simultaneous-arrival', 'Arrival timing: smooth, separated paths', 'Shanmugavel et al., 2010'],
      ['multi-coverage', 'Coverage with several vehicles', 'Karapetyan et al., 2018'],
      ['cooperative-timing', 'Arrival timing: path lengthening', 'Chen, Wang, and Shi, 2023'],
      ['prescribed-length', 'Paths of a prescribed length', 'Chen, Wang, and Shi, 2023']]],
    ['Wind and obstacles', [
      ['convex-polygon', 'Path inside a convex polygon', 'Agarwal et al., 2002'],
      ['dubins-wind', 'Minimum time in uniform wind', 'Techy and Woolsey, 2009'],
      ['robust-dubins', 'Feasible paths under disturbances', 'Wolek and Woolsey, 2015'],
      ['hybrid-theta', 'Integral constraints (Hybrid Theta*)', 'Manyam et al., 2024'],
      ['obstacles', 'Sampling-based planning (RRT*)', 'Karaman and Frazzoli, 2011'],
      ['rrtx', 'Anytime replanning (RRTX)', 'Otte and Frazzoli, 2016'],
      ['tangent-graph', 'Tangent graph among obstacles', 'Boissonnat and Lazard, 1996'],
      ['state-lattice', 'State lattice search', 'Pivtoraiko et al., 2009']]],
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
  FAMILIES.forEach(([name, leaves]) => {
    const d = document.createElement('details'), s = document.createElement('summary'), ul = document.createElement('ul');
    s.textContent = name + ' (' + leaves.length + ')';
    leaves.forEach(([page, method, who]) => {
      const li = document.createElement('li'), a = document.createElement('a');
      a.href = page + '.html'; a.textContent = method;
      li.append(a, ' (' + who + ')');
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
    leaves.forEach(([page, method, who], j) => {
      const ly = y + (j - (leaves.length - 1) / 2) * 70;
      make('path', { d: curve(480, y, 560, ly) }, branch);
      const g = box(560, ly, 430, 58, [method, who], 'fm-leaf', page + '.html');
      branch.append(g);
    });
    const node = box(230, y, 250, 56, [name], 'fm-family', () => show(open === i ? -1 : i));
    return { y, leaves, trunk, branch, node };
  });
  box(0, mid, 170, 64, ['Dubins path'], 'fm-root', () => show(-1));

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
