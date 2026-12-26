// With ?embed in the address, a planner page shows only its visualizer and the
// text next to it, for use inside the tabs of the front page.
// Planner pages keep their reachable set hidden. It is shown only with ?reach,
// inside the Reachable sets page.
(function () {
  if (/[?&]reach\b/.test(location.search)) return;
  const box = document.querySelector('main .reach-embed, main .reach-3d');
  for (let e = box; e; e = e.previousElementSibling) {
    e.style.display = 'none';
    if (/^H[23]$/.test(e.tagName)) break;
  }
})();

// With ?reach, the page shows only its reachable set, for use below the
// visualizer of the front page.
(function () {
  if (!/[?&]reach\b/.test(location.search)) return;
  const main = document.querySelector('main'), box = main && main.querySelector('.reach-embed, .reach-3d');
  if (!box) return;
  document.querySelectorAll('header.site, .hero, footer.site').forEach(e => { e.style.display = 'none'; });
  const keep = new Set([box]);
  for (let e = box.previousElementSibling; e && !/^H[23]$/.test(e.tagName) && !e.classList.contains('viz-wrap') && !e.classList.contains('hint'); e = e.previousElementSibling) {
    e.innerHTML = e.innerHTML.replace('The vehicle parameters are taken from the sliders above.', '');
    keep.add(e);
  }
  [...main.children].forEach(e => { if (!keep.has(e)) e.style.display = 'none'; });
  main.style.margin = '0';
  main.style.padding = '0 2px';
  document.body.style.minHeight = '0';
  if (window.frameElement) {
    new ResizeObserver(() => { window.frameElement.style.height = Math.ceil(main.getBoundingClientRect().bottom) + 48 + 'px'; }).observe(main);
  }
})();

(function () {
  if (!/[?&]embed\b/.test(location.search)) return;
  const hide = e => { e.style.display = 'none'; };
  document.querySelectorAll('header.site, .hero, footer.site').forEach(hide);
  const main = document.querySelector('main'), viz = main && main.querySelector(':scope > .viz-wrap');
  if (!viz) return;
  const keep = new Set([viz]);
  // the instructions above the visualizer
  for (let e = viz.previousElementSibling; e && e.tagName === 'P'; e = e.previousElementSibling) keep.add(e);
  // the reference and any plots below it, up to the next section
  for (let e = viz.nextElementSibling; e && e.tagName !== 'H2'; e = e.nextElementSibling) keep.add(e);
  // the short description and the reference go above the visualizer
  const top = [...document.querySelectorAll('.hero .lede'), ...main.querySelectorAll(':scope > .refblock')];
  main.prepend(...top);
  top.forEach(e => keep.add(e));
  [...main.children].forEach(e => { if (!keep.has(e)) hide(e); });
  main.style.margin = '0';
  main.style.padding = '0 2px';
  document.body.style.minHeight = '0';
  const base = document.createElement('base');
  base.target = '_top';
  document.head.append(base);
})();
