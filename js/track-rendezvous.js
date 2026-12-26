// Earliest meeting of a Dubins car (unit speed) with a point moving on a known
// track, final heading free. No DOM access.
// JavaScript version of code/track_rendezvous.py.
// Problem and candidate paths: Y. Zheng, Z. Chen, X. Shao, and W. Zhao,
// Automatica, vol. 128, art. 109557, 2021, doi:10.1016/j.automatica.2021.109557.

const TrackRendezvous = (() => {
  const TAU = 2 * Math.PI, WORDS = ['LS', 'RS', 'LR+', 'LR-', 'RL+', 'RL-'];
  const mod2pi = (a) => { const b = ((a % TAU) + TAU) % TAU; return TAU - b < 1e-7 ? 0 : b; };

  // Paths from a pose to a point. name -> [length, first arc angle, second part].
  function candidates(start, p, r) {
    const dx = p.x - start.x, dy = p.y - start.y;
    const ahead = dx * Math.cos(start.th) + dy * Math.sin(start.th);
    const left = -dx * Math.sin(start.th) + dy * Math.cos(start.th);
    const out = {};
    for (const [first, second, side] of [['L', 'R', left], ['R', 'L', -left]]) {
      // Frame of a left turn: the turning center is at (0, r).
      const qx = ahead, qy = side - r, d = Math.hypot(qx, qy), psi = Math.atan2(qy, qx);
      if (d >= r - 1e-12) {
        const s = Math.sqrt(Math.max(0, d * d - r * r)), a = mod2pi(psi + Math.atan2(r, s));
        out[first + 'S'] = [r * a + s, a, s];
      }
      if (d >= r - 1e-12 && d <= 3 * r + 1e-12) {
        const delta = Math.acos(Math.max(-1, Math.min(1, (d * d + 3 * r * r) / (4 * r * d))));
        for (const [sign, mark] of [[1, '+'], [-1, '-']]) {
          const a = mod2pi(psi + Math.PI / 2 + sign * delta);
          const cx = 2 * r * Math.sin(a), cy = r - 2 * r * Math.cos(a);
          const b = mod2pi(a + Math.PI / 2 - Math.atan2(side - cy, ahead - cx));
          out[first + second + mark] = [r * (a + b), a, b];
        }
      }
    }
    return out;
  }

  function samplePath(start, name, path, r, step = 0.04) {
    let { x, y, th } = start;
    const turn = name[0] === 'L' ? 1 : -1;
    const parts = [[turn, r * path[1]], name[1] === 'S' ? [0, path[2]] : [-turn, r * path[2]]];
    const poses = [{ x, y, th }];
    for (const [u, length] of parts) {
      const n = Math.max(1, Math.ceil(length / step)), ds = length / n;
      for (let i = 0; i < n; i++) {
        if (u === 0) { x += ds * Math.cos(th); y += ds * Math.sin(th); }
        else {
          const next = th + u * ds / r;
          x += u * r * (Math.sin(next) - Math.sin(th));
          y -= u * r * (Math.cos(next) - Math.cos(th));
          th = next;
        }
        poses.push({ x, y, th });
      }
    }
    return poses;
  }

  // Track with constant speed. cfg: kind ('line', 'circle', 'eight', 'wave'),
  // origin, speed, angle, size, phase (fraction of a lap), dir (1 or -1).
  function track(cfg) {
    const { kind, origin, speed, angle = 0, size = 2, phase = 0, dir = 1 } = cfg;
    const c = Math.cos(angle), s = Math.sin(angle);
    let table, arc;
    if (kind === 'eight' || kind === 'wave') {
      table = Array.from({ length: 1001 }, (_, i) => {
        const u = TAU * i / 1000;
        return kind === 'eight' ? [size * Math.sin(u), size / 2 * Math.sin(2 * u)] : [2 * size * u / TAU, 0.4 * size * Math.sin(u)];
      });
      arc = [0];
      for (let i = 1; i < table.length; i++) arc.push(arc[i - 1] + Math.hypot(table[i][0] - table[i - 1][0], table[i][1] - table[i - 1][1]));
    }
    function position(t) {
      const travel = dir * speed * t;
      let x, y;
      if (kind === 'line') { x = travel; y = 0; }
      else if (kind === 'circle') { const u = TAU * phase + travel / size; x = size * Math.cos(u); y = size * Math.sin(u); }
      else {
        const lap = arc[arc.length - 1];
        let d = phase * lap + travel;
        const laps = Math.floor(d / lap);
        d -= laps * lap;
        let lo = 1, hi = arc.length - 1;
        while (lo < hi) { const m = (lo + hi) >> 1; if (arc[m] < d) lo = m + 1; else hi = m; }
        const f = (d - arc[lo - 1]) / (arc[lo] - arc[lo - 1]);
        x = table[lo - 1][0] + f * (table[lo][0] - table[lo - 1][0]);
        y = table[lo - 1][1] + f * (table[lo][1] - table[lo - 1][1]);
        if (kind === 'wave') x += laps * 2 * size;
      }
      return { x: origin.x + c * x - s * y, y: origin.y + s * x + c * y };
    }
    // One lap or wavelength, for drawing a closed track or a wave.
    const lap = kind === 'circle' ? TAU * size : arc ? arc[arc.length - 1] : 0;
    return { position, lap };
  }

  // Smallest t at which a candidate length equals t, or null.
  function solve(start, trk, r, tMax = 80, dt = 0.02) {
    const lags = (t) => {
      const row = candidates(start, trk.position(t), r);
      return WORDS.map((w) => (row[w] ? row[w][0] - t : Infinity));
    };
    const p0 = trk.position(0);
    if (Math.hypot(p0.x - start.x, p0.y - start.y) < 1e-9) return { t: 0, name: 'LS', path: [0, 0, 0], point: p0 };
    let previous = lags(0);
    const n = Math.round(tMax / dt);
    for (let i = 1; i <= n; i++) {
      const t = i * dt, current = lags(t);
      let best = null;
      WORDS.forEach((name, j) => {
        const positive = previous[j] > 0;
        if (positive === (current[j] > 0)) return;
        let lo = t - dt, hi = t;
        for (let m = 0; m < 50; m++) { const mid = (lo + hi) / 2; if ((lags(mid)[j] > 0) === positive) lo = mid; else hi = mid; }
        // A sign change caused by a jump in the length is not a root.
        if (Math.abs(lags(hi)[j]) < 1e-6 && (!best || hi < best.t)) {
          const point = trk.position(hi);
          best = { t: hi, name, point, path: candidates(start, point, r)[name] };
        }
      });
      if (best) return best;
      previous = current;
    }
    return null;
  }

  return { WORDS, candidates, samplePath, track, solve };
})();
if (typeof module !== 'undefined') module.exports = TrackRendezvous;
