// Visualizer for paths with different left and right turning radii.

(function () {
  const $ = (id) => document.getElementById(id);
  const GRAY = '#555555';
  let dubins = null;

  PlanarViz.create({
    start: { x: -2, y: -1, th: 0 },
    goal: { x: 2, y: 1, th: 0 },
    r: 1,
    unit: 'units',
    solve(state) {
      dubins = DubinsCore.shortestPath(state.start, state.goal, state.r);
      return AsymmetricDubins.candidates(state.start, state.goal, state.r, state.rR).map((c) => ({
        word: c.word, cost: c.length, seg: c.seg,
        points: AsymmetricDubins.sample(state.start, c.word, c.seg, state.r, state.rR),
      }));
    },
    describe: (sel) => 'segments: ' + sel.seg.map((v) => v.toFixed(2)).join(', '),
    overlay(api, state) {
      if (!$('show-dubins').checked || !dubins) return;
      // The rev flag draws a dashed line.
      const pts = DubinsCore.samplePath(state.start, dubins.word, dubins.tpq, state.r, 0.05)
        .map((p) => ({ ...p, rev: true }));
      api.line(pts, GRAY, 1.8, 1);
    },
    after() {
      $('dubins-out').textContent = dubins ? dubins.word + ', ' + dubins.length.toFixed(3) : '--';
    },
  });
})();
