// Interactive map of the Dubins path families: a family expands into its
// planners, and the center (or the back button) returns to all families.

(function () {
  const FAMILIES = [
    ['3D and sphere', [['dubins-airplane', 'Dubins airplane'], ['dubins-3d-curvature', '3D with bounded curvature'], ['chitsaz', 'Chitsaz and LaValle airplane'], ['vana-owen', 'Vana and Owen (Moll)'], ['gliding-dubins', 'Gliding'], ['dubins-sphere', 'Sphere']]],
    ['Turning and speed', [['variable-speed', 'Variable speed'], ['multiradius', 'Multiple radii'], ['multispeed', 'Multiple speeds'], ['decaying-speed', 'Decaying speed'], ['asymmetric-dubins', 'Asymmetric turns'], ['weighted-dubins', 'Weighted turns']]],
    ['Reverse and smoothness', [['reeds-shepp', 'Reeds and Shepp car'], ['clothoid', 'Clothoid paths'], ['diff-drive', 'Differential drive']]],
    ['Goals and waypoints', [['free-heading', 'Free final heading'], ['dubins-interval', 'Heading interval'], ['three-point', 'Three points'], ['path-to-circle', 'Path to a circle'], ['path-to-line', 'Path to a line'], ['moving-point', 'Moving-point rendezvous']]],
    ['Tours and teams', [['dubins-tsp', 'Dubins TSP'], ['dtspn', 'TSP with neighborhoods'], ['orbiting-dtsp', 'Orbiting TSP'], ['orienteering', 'Orienteering'], ['cooperative-timing', 'Cooperative timing']]],
    ['Environment', [['dubins-wind', 'Wind'], ['robust-dubins', 'Robust to disturbances'], ['obstacles', 'Obstacles']]],
  ];
  const map = document.getElementById('family-map'), back = document.getElementById('map-back');
  const SVG = 'http://www.w3.org/2000/svg';

  function node(text, x, y, cls, action) {
    const el = document.createElement(typeof action === 'string' ? 'a' : 'button');
    if (typeof action === 'string') el.href = action;
    else { el.type = 'button'; el.addEventListener('click', action); }
    el.className = 'fm-node ' + cls;
    el.textContent = text;
    el.dataset.x = x; el.dataset.y = y;
    el.style.left = '50%'; el.style.top = '50%';
    return el;
  }

  function show(index) {
    const family = FAMILIES[index];
    const items = family ? family[1] : FAMILIES;
    const lines = document.createElementNS(SVG, 'svg');
    lines.setAttribute('viewBox', '0 0 100 100');
    lines.setAttribute('preserveAspectRatio', 'none');
    const center = family ? node(family[0], 50, 50, 'fm-center', () => show())
      : node('Dubins path', 50, 50, 'fm-center', 'dubins-2d.html');
    const children = items.map((item, i) => {
      const a = -Math.PI / 2 + i * 2 * Math.PI / items.length + (items.length === 2 ? Math.PI / 2 : 0);
      const x = 50 + 36 * Math.cos(a), y = 50 + 40 * Math.sin(a);
      const line = document.createElementNS(SVG, 'line');
      Object.entries({ x1: 50, y1: 50, x2: x, y2: y }).forEach(([k, v]) => line.setAttribute(k, v));
      lines.append(line);
      return family ? node(item[1], x, y, 'fm-leaf', item[0] + '.html')
        : node(item[0] + ' (' + item[1].length + ')', x, y, 'fm-family', () => show(i));
    });
    map.replaceChildren(lines, center, ...children);
    back.hidden = !family;
    map.getBoundingClientRect();  // apply the start position before moving
    children.concat(center).forEach((el) => { el.style.left = el.dataset.x + '%'; el.style.top = el.dataset.y + '%'; });
    map.classList.remove('fm-in'); map.getBoundingClientRect(); map.classList.add('fm-in');
  }

  back.addEventListener('click', () => show());
  show();
})();
