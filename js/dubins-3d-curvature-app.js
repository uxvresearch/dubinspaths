// Bounded curvature and pitch angle page. Start position is the origin.
(function () {
  const rad = d => d * Math.PI / 180, deg = a => a * 180 / Math.PI;
  Dubins3DView.run({
    limits: v => [rad(v.gmin), rad(v.gmax)],
    solve(v) {
      const gmin = rad(v.gmin), gmax = rad(v.gmax);
      const clamp = g => Math.max(gmin, Math.min(gmax, rad(g)));
      const p0 = { x: 0, y: 0, z: 0, th: rad(v.th0), pitch: clamp(v.g0) };
      const p1 = { x: v.x, y: v.y, z: v.z, th: rad(v.th1), pitch: clamp(v.g1) };
      document.getElementById('multiplier').disabled = v.optimize;
      let found, message = '';
      if (v.optimize) {
        found = Dubins3DCurvature.candidates(p0, p1, v.r, gmin, gmax);
      } else {
        const m = v.multiplier;
        found = ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL', 'LLL']
          .map(w => Dubins3DCurvature.build(p0, p1, v.r, gmin, gmax, m, w))
          .filter(c => c).sort((a, b) => a.length - b.length);
        if (!found.length) message = 'No path satisfies the pitch limits at this radius multiplier.';
      }
      if (p0.pitch !== rad(v.g0) || p1.pitch !== rad(v.g1))
        message += ' A start or goal pitch angle was clipped to the limits.';
      const items = found.map(c => ({
        id: c.word,
        label: c.word + ' horizontal, ' + c.vword + ' vertical, length ' + c.length.toFixed(2),
        points: Dubins3DCurvature.sample(p0, c, Math.max(v.r / 20, c.length / 1500)),
        readout: [
          'horizontal word: ' + c.word,
          'vertical word: ' + c.vword,
          'length: ' + c.length.toFixed(3),
          'radius multiplier \\(m\\): ' + c.m.toFixed(4),
          'horizontal radius: ' + c.rh.toFixed(3),
          'vertical radius: ' + (Number.isFinite(c.rv) ? c.rv.toFixed(3) : '∞'),
          'pitch limits: ' + deg(gmin).toFixed(0) + ' to ' + deg(gmax).toFixed(0) + ' deg'
        ]
      }));
      return { items, message: message.trim() };
    }
  });
})();
