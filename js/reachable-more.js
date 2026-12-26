// Adds the other vehicle models to the model menu of the Reachable sets page.
// Each of these is drawn by the reachable set of its planner page, in a frame.
(function () {
  const MORE = {
    'airplane-time': ['chitsaz', 'Dubins airplane, time-optimal'],
    'airplane-owen': ['dubins-airplane', 'Dubins airplane with climb limit'],
    'curvature-pitch': ['dubins-3d-curvature', '3D path with curvature and pitch limits'],
    underwater: ['vana-owen', '3D Dubins, underwater'],
    gliding: ['gliding-dubins', 'Gliding Dubins car'],
    clothoid: ['clothoid', 'Continuous curvature (clothoids)'],
    decaying: ['decaying-speed', 'Decaying speed'],
    diff: ['diff-drive', 'Differential drive'],
    multiradius: ['multiradius', 'Multiple turn radii'],
    multispeed: ['multispeed', 'Multispeed model'],
    robust: ['robust-dubins', 'Robust Dubins car'],
    variable: ['variable-speed', 'Variable speed'],
    weighted: ['weighted-dubins', 'Weighted turns'],
  };
  const select = document.getElementById('model'), main = document.querySelector('main');
  const own = [...select.options], viz = main.querySelector('.viz-wrap');

  // The menu moves above the figures so that it stays visible for every model.
  const menu = document.createElement('div');
  menu.className = 'control';
  menu.append(select.closest('.control').querySelector('label'), select);
  const frame = document.createElement('iframe'), read = document.createElement('a'), link = document.createElement('p');
  frame.scrolling = 'no';
  frame.style.cssText = 'display:block;width:100%;height:640px;border:0';
  read.textContent = 'Read the full description of this planner';
  link.append(read);
  viz.before(menu, frame, link);

  const added = Object.entries(MORE).map(([value, [, label]]) => new Option(label, value));
  [...own, ...added].sort((a, b) => a.text.localeCompare(b.text)).forEach(o => select.add(o));
  select.value = 'dubins';

  // The other text of this page describes the models that the page draws itself.
  const rest = [...main.children].filter(e => e !== menu && e !== frame && e !== link);
  function choose() {
    const page = MORE[select.value];
    frame.hidden = link.hidden = !page;
    rest.forEach(e => { e.hidden = Boolean(page); });
    if (page) {
      frame.title = 'Reachable set: ' + page[1];
      frame.src = page[0] + '.html?reach';
      read.href = page[0] + '.html';
    } else window.dispatchEvent(new Event('resize'));
  }
  // Models of the frame are handled here only.
  select.addEventListener('change', e => {
    if (MORE[select.value]) e.stopImmediatePropagation();
    choose();
  }, true);
  choose();
  window.decoratePicker(select, 'Select a vehicle model from the drop-down');
})();
