// Gliding (engine-out) page. The runway threshold is at the origin.
(function () {
  const rad = d => d * Math.PI / 180;
  const params = v => ({ rL: v.rl, rR: v.rr, E: v.e, kL: v.kl, kR: v.kr, dmin: v.dmin, dmax: v.dmax });
  Dubins3DView.run({
    // straight glide and the steeper of the two turning glides
    limits: v => [-Math.atan(1 / (v.e * Math.min(v.kl, v.kr))), -Math.atan(1 / v.e)],
    solve(v) {
      const start = { x: v.x, y: v.y, th: rad(v.th), h: v.h };
      const p = params(v);
      const res = GlidingDubins.plan(start, p);
      const items = res.candidates.map(c => {
        const turns = c.turns ? c.turns + (c.turns > 1 ? ' full turns' : ' full turn') : 'no full turn';
        return {
          id: c.word,
          label: c.word + ', ' + turns + ', final ' + c.final.toFixed(0),
          points: GlidingDubins.sample(start, c, p, c.length / 1200),
          readout: [
            'planar word: ' + c.word,
            turns + (c.turns ? ', radius ' + c.radius.toFixed(0) : ''),
            'final approach: ' + c.final.toFixed(0),
            'horizontal length: ' + c.length.toFixed(0),
            'altitude lost: ' + c.loss.toFixed(1),
            'least possible loss: ' + res.minLoss.toFixed(1)
          ]
        };
      });
      const need = res.minLoss.toFixed(0);
      const message = items.length ? 'Excess altitude: ' + Math.max(0, v.h - res.minLoss).toFixed(0) + '.'
        : v.h < res.minLoss ? 'The runway is out of reach. At least ' + need + ' of altitude is needed.'
        : 'No path of this family loses exactly ' + v.h + '. The excess is less than one full circle.';
      return { items, message };
    }
  });
})();
