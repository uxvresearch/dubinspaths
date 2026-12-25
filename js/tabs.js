// Front-page tabs, one for each family of problems. The point-to-point panel is
// part of the page; the other panels load a planner page in a frame.
(function () {
  // Entries ending in .html are planner pages shown in a frame. The 2D and 3D
  // tabs also list the planners of the front-page canvas, read from Planners.
  const FAMILIES = [
    { id: '2d', label: '2D', dim: 2, pages: [['clothoid.html', 'Continuous curvature (clothoids)'], ['weighted-dubins.html', 'Weighted turns'], ['diff-drive.html', 'Differential drive']] },
    { id: '3d', label: '3D', dim: 3, pages: [['vana-owen.html', '3D Dubins, underwater (Moll, Vana–Owen)']] },
    { id: 'gliding', label: 'Gliding', pages: [['gliding-dubins.html', 'Gliding Dubins paths, with asymmetric turns']] },
    { id: 'waypoints', label: 'Circles and waypoints', pages: [
      ['free-heading.html', 'Free final heading'],
      ['dubins-interval.html', 'Heading intervals'],
      ['path-to-circle.html', 'Path to a circle'],
      ['path-to-line.html', 'Path to a line'],
      ['moving-point.html', 'Rendezvous with a moving point'], ['prescribed-length.html', 'Prescribed length'],
      ['three-point.html', 'Through three points'],
    ] },
    { id: 'obstacles', label: 'Obstacles', pages: [['obstacles.html', 'Dubins among obstacles'], ['tangent-graph.html', 'Tangent graph'], ['state-lattice.html', 'State lattice']] },
    { id: 'tours', label: 'Dubins TSP', pages: [
      ['dubins-tsp.html', 'Dubins TSP'], ['multi-tsp.html', 'Multi-vehicle TSP'],
      ['dtspn.html', 'Dubins TSP with neighborhoods'],
      ['orienteering.html', 'Dubins orienteering'],
      ['orbiting-dtsp.html', 'Orbiting Dubins TSP'],
    ] },
    { id: 'team', label: 'Multiple vehicles', pages: [['cooperative-timing.html', 'Cooperative timing']] },
  ];
  FAMILIES.sort((a, b) => a.label.localeCompare(b.label));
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
    canvasPanel.hidden = isPage;
    other.hidden = !isPage;
    reach.hidden = isPage;
    if (!isPage) {
      reachFrame.title = 'Reachable set of ' + title.textContent;
      reachFrame.src = PAGES[select.value] + '.html?reach';
    }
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

  // Reachable set of the selected planner, below its reference.
  const reach = document.createElement('div'), reachTitle = document.createElement('h3'), reachFrame = document.createElement('iframe');
  reachTitle.textContent = 'Reachable set';
  reachFrame.scrolling = 'no';
  reachFrame.style.cssText = 'display:block;width:100%;height:620px;border:0';
  reach.append(reachTitle, reachFrame);
  [...document.querySelectorAll('[data-ref]')].pop().after(reach);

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
  }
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
