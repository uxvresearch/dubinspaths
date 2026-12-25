// Visualizer for the Dubins interval problem.

(function () {
  const $ = (id) => document.getElementById(id);
  const GRAY = '#555555', RAD = Math.PI / 180;
  const deg = (a) => (a / RAD).toFixed(1) + ' deg';

  const interval = (pose, half) => ({ lo: pose.th - half * RAD, width: 2 * half * RAD });

  // Shaded sector for the allowed headings at a marker.
  function sector(api, pose, iv, color) {
    const ctx = api.ctx, p = api.toScreen(pose.x, pose.y);
    const reach = api.toScreen(pose.x + 1.3, pose.y).x - p.x;
    ctx.save();
    ctx.fillStyle = color; ctx.globalAlpha = 0.14;
    ctx.beginPath(); ctx.moveTo(p.x, p.y);
    // Canvas angles are clockwise because the y axis points down.
    ctx.arc(p.x, p.y, reach, -(iv.lo + iv.width), -iv.lo);
    ctx.closePath(); ctx.fill(); ctx.restore();
  }

  // Short line along the heading chosen by the path.
  function heading(api, pose, th, color) {
    api.line([pose, { x: pose.x + 1.3 * Math.cos(th), y: pose.y + 1.3 * Math.sin(th) }], color, 1.5, 1);
  }

  PlanarViz.create({
    start: { x: -2.5, y: -1, th: 1.9 },
    goal: { x: 2.5, y: 1, th: -1.2 },
    r: 1,
    unit: 'units',
    solve(state) {
      return DubinsInterval.candidates(state.start, state.goal, interval(state.start, state.h0), interval(state.goal, state.h1), state.r)
        .map((c) => ({
          word: c.word, cost: c.length, segments: c.segments, th0: c.startHeading, th1: c.goalHeading,
          points: FreeHeading.sample({ x: state.start.x, y: state.start.y, th: c.startHeading }, c.segments, state.r),
        }));
    },
    describe: (sel) => sel.segments.map(([k, v]) => (k === 'S' ? 'line ' : 'arc ' + k + ' ') + v.toFixed(2)).join(', '),
    overlay(api, state, selected) {
      sector(api, state.start, interval(state.start, state.h0), '#0b5394');
      sector(api, state.goal, interval(state.goal, state.h1), '#a4450f');
      if ($('show-center').checked) {
        const d = DubinsCore.shortestPath(state.start, state.goal, state.r);
        // The rev flag draws a dashed line.
        api.line(DubinsCore.samplePath(state.start, d.word, d.tpq, state.r, 0.05).map((p) => ({ ...p, rev: true })), GRAY, 1.8, 1);
      }
      if (selected) {
        heading(api, state.start, selected.th0, '#0b5394');
        heading(api, state.goal, selected.th1, '#a4450f');
      }
    },
    after(state, selected) {
      $('th0-out').textContent = selected ? deg(selected.th0) : '--';
      $('th1-out').textContent = selected ? deg(selected.th1) : '--';
      const d = DubinsCore.shortestPath(state.start, state.goal, state.r);
      $('center-out').textContent = d.word + ', ' + d.length.toFixed(3);
    },
  });
})();
