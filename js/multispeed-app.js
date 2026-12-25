// Visualizer for the generalized multispeed Dubins motion model.

(function () {
  const $ = (id) => document.getElementById(id);
  const GRAY = '#555555', SLOW = '#e0b070';
  const W = 1, VMAX = 1;  // turn rate and maximum speed from the paper
  let dubins = null;

  PlanarViz.create({
    start: { x: -1.5, y: -0.5, th: Math.PI / 2 },
    goal: { x: 1.5, y: 0.5, th: Math.PI / 2 },
    r: VMAX / W,
    unit: 's',
    solve(state) {
      const k = Number($('speeds').value), vmin = state.vmin;
      dubins = DubinsCore.shortestPath(state.start, state.goal, state.r);
      return Multispeed.candidates(state.start, state.goal, { k, vmin, vmax: VMAX, w: W }).map((c) => ({
        word: Multispeed.name({ ...c, vmin }, k), cost: c.time, v: c.v, tau: c.tau,
        points: Multispeed.sample(state.start, c, W),
      }));
    },
    describe: (sel) => 'speeds (m/s): ' + sel.v.map((v) => v.toFixed(2)).join(', ')
      + '; durations (s): ' + sel.tau.map((t) => t.toFixed(2)).join(', '),
    overlay(api, state, sel) {
      // Pale band under the parts flown below the maximum speed.
      let run = [];
      const flush = () => { if (run.length > 1) api.line(run, SLOW, 10, 0.7); run = []; };
      (sel ? sel.points : []).forEach((p) => { if (p.v < VMAX - 1e-9) run.push(p); else flush(); });
      flush();
      if ($('show-dubins').checked && dubins) {
        // The rev flag draws a dashed line.
        const pts = DubinsCore.samplePath(state.start, dubins.word, dubins.tpq, state.r, 0.05)
          .map((p) => ({ ...p, rev: true }));
        api.line(pts, GRAY, 1.8, 1);
      }
    },
    after(state, selected, all) {
      $('dubins-out').textContent = dubins ? dubins.word + ', ' + (dubins.length / VMAX).toFixed(3) + ' s' : '--';
      $('count-out').textContent = all.length;
    },
  });
})();
