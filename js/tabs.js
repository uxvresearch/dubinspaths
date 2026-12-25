// Front-page tabs, one for each family of problems. The point-to-point panel is
// part of the page; the other panels load a planner page in a frame.
(function () {
  const FAMILIES = [
    { id: 'p2p', label: 'Point to point' },
    { id: 'more', label: 'More point-to-point', pages: [
      ['clothoid.html', 'Continuous curvature (clothoids)'],
      ['vana-owen.html', '3D Dubins, underwater (Vana–Owen)'],
    ] },
    { id: 'obstacles', label: 'Obstacles', pages: [['obstacles.html', 'Dubins among obstacles']] },
    { id: 'tours', label: 'Dubins TSP', pages: [
      ['dubins-tsp.html', 'Dubins TSP'],
      ['orbiting-dtsp.html', 'Orbiting Dubins TSP'],
    ] },
    { id: 'team', label: 'Multiple vehicles', pages: [['cooperative-timing.html', 'Cooperative timing']] },
  ];
  const $ = id => document.getElementById(id);
  const bar = $('tabs'), p2p = $('panel-p2p'), other = $('panel-other'), select = $('family-planner');
  const frame = $('family-frame'), link = $('family-link');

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
    link.href = select.value;
    frame.title = select.options[select.selectedIndex].text;
    frame.src = select.value + '?embed';
  }
  select.addEventListener('change', load);

  function show(family) {
    bar.querySelectorAll('button').forEach(b => b.setAttribute('aria-selected', b.dataset.id === family.id));
    p2p.hidden = family.id !== 'p2p';
    other.hidden = family.id === 'p2p';
    if (family.id === 'p2p') { window.dispatchEvent(new Event('resize')); return; }
    select.textContent = '';
    [...family.pages].sort((a, b) => a[1].localeCompare(b[1]))
      .forEach(([file, label]) => select.append(new Option(label, file)));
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
  show(FAMILIES.find(f => '#' + f.id === location.hash) || FAMILIES[0]);
})();
