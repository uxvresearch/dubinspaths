// Front-page tabs, one for each family of problems. The point-to-point panel is
// part of the page; the other panels load a planner page in a frame.
(function () {
  // Entries ending in .html are planner pages shown in a frame. The 2D and 3D
  // tabs also list the planners of the front-page canvas, read from Planners.
  const FAMILIES = [
    { id: '2d', label: '2D', dim: 2, pages: [['heterogeneous-media.html', 'Dubins paths in heterogeneous media'], ['elastica.html', 'Euler elastica paths'], ['sharpness-continuous.html', 'Sharpness-continuous paths'], ['minimax-curvature.html', 'Curves of minimax curvature'], ['hyperbolic-dubins.html', 'Dubins paths on the hyperbolic plane'], ['clothoid.html', 'Continuous curvature (clothoids)'], ['weighted-dubins.html', 'Weighted turns'], ['path-smoothing.html', 'Path smoothing with Bézier spirals']] },
    { id: '3d', label: '3D', dim: 3, pages: [['parafoil-guidance.html', 'Parafoil terminal guidance'], ['curvature-3d.html', 'Shortest 3D paths with a curvature bound'], ['engine-out-landing.html', 'Gliding to a landing with wind and obstacles'], ['glider-energy.html', 'Gliding with minimum energy loss'], ['soaring-paths.html', 'Gliding with a quadratic glide polar'], ['gliding-dubins.html', 'Gliding with asymmetric turns'], ['airplane-wind.html', '3D Dubins airplane in wind'], ['pitch-yaw-dubins.html', '3D Dubins with pitch and yaw rate limits'], ['vana-owen.html', '3D Dubins, underwater'], ['csc-3d.html', '3D CSC paths (all solutions)'], ['sphere-reeds-shepp.html', 'Reeds–Shepp on a sphere']] },
    { id: 'waypoints', label: 'Goals and waypoints', pages: [['moving-goal-rendezvous.html', 'Speed-varying rendezvous with a moving target'], ['waypoint-gates.html', 'Lower bounds with Dubins gates'], ['forced-landing.html', 'Forced landing with free heading'], 
      ['free-heading.html', 'Free final heading'],
      ['dubins-interval.html', 'Heading intervals'],
      ['arc-to-arc.html', 'Arc-to-arc shortest path'], ['point-sequence.html', 'Path through a sequence of points'], ['path-to-circle.html', 'Path to a circle'],
      ['path-to-line.html', 'Path to a line'],
      ['polygon-exit.html', 'Leaving a polygon'],
      ['moving-circle.html', 'Path to a moving circle'], ['moving-point.html', 'Rendezvous with a moving point'], ['racetrack-rendezvous.html', 'Rendezvous on a racetrack path'], ['range-fov.html', 'Range and field of view at the goal'], ['prescribed-length.html', 'Prescribed length'],
      ['three-point.html', 'Through three points'], ['track-rendezvous.html', 'Rendezvous on a known track'],
    ] },
    { id: 'obstacles', label: 'Obstacles', pages: [['maneuver-automaton.html', 'Maneuver automaton motion planning'], ['polygon-car.html', 'Shortest path to obstacles for a polygonal car'], ['moving-obstacles.html', 'Moving obstacles (Hamilton–Jacobi)'], ['hybrid-theta.html', 'Integral constraints (Hybrid Theta*)'], ['obstacles.html', 'Dubins among obstacles'], ['rrtx.html', 'RRTX replanning'], ['tangent-graph.html', 'Tangent graph'], ['state-lattice.html', 'State lattice'], ['convex-polygon.html', 'Path inside a convex polygon']] },
    { id: 'tours', label: 'Dubins TSP', pages: [['variable-speed-tsp.html', 'Variable-speed Dubins TSP'], ['dynamic-routing.html', 'Dynamic routing for a Dubins vehicle'], ['dubins-coverage.html', 'Coverage of a region with holes'], ['dubins-airplane-tsp.html', 'Dubins airplane inspection tour'], ['bezier-surveillance.html', 'Inspection tour with Bézier curves'], 
      ['dubins-tsp.html', 'Dubins TSP'], ['multi-tsp.html', 'Multi-vehicle TSP'],
      ['dtspn.html', 'Dubins TSP with neighborhoods'],
      ['orienteering.html', 'Dubins orienteering'],
      ['orbiting-dtsp.html', 'Orbiting Dubins TSP'],
    ] },
    { id: 'team', label: 'Multiple vehicles', pages: [['multi-rendezvous.html', 'Rendezvous of several vehicles'], ['cooperative-timing.html', 'Arrival timing: path lengthening'], ['car-like-mapf.html', 'Car-like multi-vehicle path finding'], ['simultaneous-arrival.html', 'Arrival timing: smooth, separated paths'], ['multi-coverage.html', 'Coverage with several vehicles'], ['field-coverage.html', 'Field coverage with headland turns']] },
  ];
  FAMILIES.sort((a, b) => a.label.localeCompare(b.label));
  FAMILIES.forEach(f => f.pages.sort((a, b) => a[1].localeCompare(b[1])));
  const $ = id => document.getElementById(id);
  const bar = $('tabs'), canvasPanel = $('panel-p2p'), other = $('panel-other'), select = $('family-planner');
  const frame = $('family-frame'), link = $('family-link'), planner = $('planner');
  planner.closest('.control').hidden = true;

  // Full page of each planner drawn on the front-page canvas.
  const PAGES = {
    dubins: 'dubins-2d', wind: 'dubins-wind', asymmetric: 'asymmetric-dubins', multispeed: 'multispeed',
    'reeds-shepp': 'reeds-shepp', 'robust-dubins': 'robust-dubins', multiradius: 'multiradius',
    variable: 'variable-speed', decaying: 'decaying-speed', 'airplane-owen': 'dubins-airplane',
    'curvature-pitch': 'dubins-3d-curvature', 'airplane-time': 'chitsaz', sphere: 'dubins-sphere',
  };
  // Section title of the selected planner, with a button to its full description.
  const head = document.createElement('div'), title = document.createElement('h2'), read = document.createElement('a');
  head.className = 'planner-head';
  read.className = 'btn';
  read.textContent = 'Read the full description \u2192';
  head.append(title, read);
  select.closest('.control').after(head);
  link.closest('p').hidden = true;

  function fit() {
    const doc = frame.contentDocument;
    if (!doc || !doc.body) return;
    const h = Math.ceil(Math.max(doc.body.offsetHeight, doc.body.scrollHeight)) + 48 + 'px';
    if (frame.style.height !== h) frame.style.height = h;
  }
  // Plots and tables are filled after the frame loads, so the height is rechecked.
  frame.addEventListener('load', fit);
  setInterval(() => { if (!other.hidden) fit(); }, 500);

  function load() {
    const isPage = select.value.endsWith('.html');
    title.textContent = select.options[select.selectedIndex].text;
    read.href = isPage ? select.value : PAGES[select.value] + '.html';
    head.append(read);  // beside the title for every planner
    canvasPanel.hidden = isPage;
    other.hidden = !isPage;
    if (isPage) {
      link.href = select.value;
      frame.title = select.options[select.selectedIndex].text;
      frame.src = select.value + '?embed';
    } else {
      planner.value = select.value;
      planner.dispatchEvent(new Event('change'));
      window.dispatchEvent(new Event('resize'));
    }
  }
  select.addEventListener('change', load);

  function show(family) {
    bar.querySelectorAll('button').forEach(b => b.setAttribute('aria-selected', b.dataset.id === family.id));
    const native = Object.entries(window.Planners)
      .filter(([, p]) => (p.dim || 2) === family.dim)
      .map(([id, p]) => [id, p.label]);
    select.textContent = '';
    native.concat(family.pages).sort((a, b) => a[1].localeCompare(b[1]))
      .forEach(([value, label]) => select.append(new Option(label, value)));
    if (family.id === '2d') select.value = 'dubins';
    load();
    redraw();
  }
  const redraw = window.decoratePicker(select, 'Select a planner from the drop-down');
  const cue = document.createElement('p');
  cue.className = 'tabs-cue';
  cue.textContent = 'Choose a category:';
  bar.before(cue);
  FAMILIES.forEach(family => {
    const b = document.createElement('button');
    b.type = 'button';
    b.role = 'tab';
    b.dataset.id = family.id;
    b.textContent = family.label;
    b.addEventListener('click', () => {
      history.replaceState(null, '', '#' + family.id);
      show(family);
    });
    bar.append(b);
  });
  show(FAMILIES.find(f => '#' + f.id === location.hash) || FAMILIES.find(f => f.id === '2d'));
})();
