// Visualizer for the free final heading, with the plot of length against the
// final heading.

(function () {
  const $ = (id) => document.getElementById(id);
  const chart = $('chart'), cc = chart.getContext('2d');
  const GRAY = '#555555', ORANGE = '#a4450f', TAU = 2 * Math.PI;
  const deg = (a) => (a * 180 / Math.PI).toFixed(1) + ' deg';

  function plot(state, best) {
    const w = chart.clientWidth, h = chart.clientHeight, dpr = window.devicePixelRatio || 1;
    chart.width = w * dpr; chart.height = h * dpr;
    cc.setTransform(dpr, 0, 0, dpr, 0, 0);
    cc.clearRect(0, 0, w, h);
    const lengths = [];
    for (let i = 0; i <= 720; i++) {
      lengths.push(DubinsCore.shortestPath(state.start, { x: state.goal.x, y: state.goal.y, th: TAU * i / 720 }, state.r).length);
    }
    const top = 1.05 * Math.max(...lengths);
    const x = (a) => 44 + (w - 54) * a / TAU;
    const y = (len) => h - 22 - (h - 40) * len / top;

    cc.font = '12px serif'; cc.fillStyle = '#1c1c1c'; cc.strokeStyle = '#cccccc'; cc.lineWidth = 1;
    cc.beginPath(); cc.moveTo(x(0), y(0)); cc.lineTo(x(TAU), y(0)); cc.stroke();
    [0, 90, 180, 270, 360].forEach((a) => cc.fillText(String(a), x(a * Math.PI / 180) - 8, h - 7));
    cc.fillText('0', 6, y(0) + 4);
    cc.fillText((top / 1.05).toFixed(1), 6, y(top / 1.05) + 4);
    cc.fillText('length against final heading (deg)', 6, 13);

    cc.strokeStyle = GRAY; cc.lineWidth = 1.5;
    cc.beginPath();
    lengths.forEach((len, i) => (i ? cc.lineTo(x(TAU * i / 720), y(len)) : cc.moveTo(x(0), y(len))));
    cc.stroke();
    cc.strokeStyle = ORANGE; cc.setLineDash([6, 4]);
    cc.beginPath(); cc.moveTo(x(0), y(best.length)); cc.lineTo(x(TAU), y(best.length)); cc.stroke();
    cc.setLineDash([]); cc.fillStyle = ORANGE;
    cc.beginPath(); cc.arc(x(best.heading), y(best.length), 4, 0, TAU); cc.fill();
  }

  let best = null;

  PlanarViz.create({
    start: { x: -2.5, y: -1, th: 1.2 },
    goal: { x: 2, y: 1.5, th: 0 },
    r: 1,
    unit: 'units',
    solve(state) {
      const all = FreeHeading.candidates(state.start, state.goal, state.r);
      best = all[0];
      // The goal marker shows the final heading of the shortest path.
      state.goal.th = best.heading;
      return all.map((c) => ({
        word: c.word, cost: c.length, heading: c.heading, segments: c.segments,
        points: FreeHeading.sample(state.start, c.segments, state.r),
      }));
    },
    describe: (sel) => sel.segments.map(([k, v]) => (k === 'S' ? 'line ' : 'arc ' + k + ' ') + v.toFixed(2)).join(', '),
    overlay(api, state) {
      if (!$('show-fixed').checked) return;
      const goal = { x: state.goal.x, y: state.goal.y, th: state.cmp * Math.PI / 180 };
      const d = DubinsCore.shortestPath(state.start, goal, state.r);
      // The rev flag draws a dashed line.
      api.line(DubinsCore.samplePath(state.start, d.word, d.tpq, state.r, 0.05).map((p) => ({ ...p, rev: true })), GRAY, 1.8, 1);
    },
    after(state, selected) {
      $('head-out').textContent = deg(selected.heading);
      const goal = { x: state.goal.x, y: state.goal.y, th: state.cmp * Math.PI / 180 };
      const d = DubinsCore.shortestPath(state.start, goal, state.r);
      $('fixed-out').textContent = d.word + ', ' + d.length.toFixed(3);
      plot(state, best);
    },
  });
})();
