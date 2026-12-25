// Page interface for the Reeds-Shepp planner.
PlanarViz.create({
  start: { x: -1, y: -0.5, th: 0.3 },
  goal: { x: 1.5, y: 1, th: 2.6 },
  r: 1.2,
  unit: 'length units',
  solve: (s) => window.Planners['reeds-shepp'].solutions(s.start, s.goal, s.r),
  describe: (sel, s, all) => {
    const gears = sel.word.match(/[+-]/g) || [];
    const reversals = gears.filter((g, i) => i && g !== gears[i - 1]).length;
    return 'direction reversals: ' + reversals + ', candidates: ' + all.length;
  },
  overlay: (api, s) => {
    if (!document.getElementById('show-dubins').checked) return;
    const d = DubinsCore.shortestPath(s.start, s.goal, s.r);
    if (d) api.line(DubinsCore.samplePath(s.start, d.word, d.tpq, s.r, 0.04), '#999999', 2.5, 0.9);
  },
});
