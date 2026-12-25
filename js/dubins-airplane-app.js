// Dubins airplane page. Start position is the origin.
(function () {
  const rad = d => d * Math.PI / 180;
  Dubins3DView.run({
    limits: v => [-rad(v.gmax), rad(v.gmax)],
    solve(v) {
      const p0 = { x: 0, y: 0, z: 0, th: rad(v.th0) };
      const p1 = { x: v.x, y: v.y, z: v.z, th: rad(v.th1) };
      const gmax = rad(v.gmax);
      const all = DubinsAirplane.candidates(p0, p1, v.r, gmax);
      const bound = DubinsAirplane.lowerBound(p0, p1, v.r, gmax);
      const step = Math.max(v.r / 20, all[0].horizontal / 1500);
      const items = all.map(c => {
        const where = c.place ? ' at the ' + c.place + ', ' + (c.turn === 'L' ? 'left' : 'right') : '';
        const label = c.word + ', ' + c.kind + where + ', length ' + c.length.toFixed(2);
        return {
          id: [c.kind, c.word, c.place, c.turn].join('/'),
          label,
          points: DubinsAirplane.sample(p0, c, step),
          readout: [
            'planar word: ' + c.word,
            'construction: ' + c.kind + where,
            'length: ' + c.length.toFixed(3),
            'lower bound: ' + bound.toFixed(3),
            'turn radius: ' + c.radius.toFixed(3),
            'pitch angle: ' + (c.pitch * 180 / Math.PI).toFixed(2) + ' deg'
          ]
        };
      });
      const need = Math.abs(p1.z) / Math.tan(gmax);
      const lmin = Math.min(...Object.values(DubinsAirplane.words(p0, p1, v.r)).map(w => w.length));
      const level = need <= lmin ? 'low' : need > lmin + 2 * Math.PI * v.r ? 'high' : 'medium';
      return { items, message: 'Altitude case: ' + level + '.' };
    }
  });
})();
