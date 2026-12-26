// Glide of least altitude loss to a landing site in constant wind with
// obstacles. Method: D. Segal, A. Bar-Gill, and N. Shimkin, arXiv:2304.06499,
// 2023. Obstacles are simplified here to convex prisms. JavaScript version of
// code/engine_out_glide.py. Units: meters, seconds, radians. x is east and y is
// north.

const EngineOut = (() => {
  const G = 9.81, RHO = 1.225;

  // Cessna 172 values of the paper's Appendix C. vMax is chosen by this site.
  const CESSNA = { cd0: 0.0329, k: 0.0599, mass: 907, area: 15.9793, vStall: 27.27, vMax: 65 };

  function aircraft(a = CESSNA) {
    return {
      ...a,
      e: 1 / (2 * Math.sqrt(a.cd0 * a.k)),                          // best glide ratio
      v0: Math.sqrt(2 * a.mass * G / (RHO * a.area)) * Math.pow(a.k / a.cd0, 0.25), // Eq. (A.10)
    };
  }

  // Altitude lost per meter over the ground at airspeed v, Eq. (8).
  function slope(ac, v, par, perp) {
    const vg = Math.sqrt(v * v - perp * perp) + par;
    return (v ** 4 + ac.v0 ** 4) / (2 * ac.e * ac.v0 ** 2 * v * vg);
  }

  // Best airspeed and glide slope along the ground track angle course.
  function best(ac, wind, course) {
    const c = Math.cos(course), s = Math.sin(course);
    const par = wind.x * c + wind.y * s, perp = -wind.x * s + wind.y * c;
    let lo = Math.max(ac.vStall, Math.hypot(perp, Math.min(0, par)) + 1e-6), hi = ac.vMax;
    if (lo >= hi) return { v: NaN, f: Infinity };
    const r = (Math.sqrt(5) - 1) / 2;
    for (let i = 0; i < 40; i++) {
      const a = hi - r * (hi - lo), b = lo + r * (hi - lo);
      if (slope(ac, a, par, perp) < slope(ac, b, par, perp)) hi = b; else lo = a;
    }
    const v = (lo + hi) / 2;
    return { v, f: slope(ac, v, par, perp), par, perp };
  }

  // Least altitude loss of a straight glide from p to q.
  function loss(ac, wind, p, q) {
    const d = Math.hypot(q.x - p.x, q.y - p.y);
    return d < 1e-9 ? 0 : d * best(ac, wind, Math.atan2(q.y - p.y, q.x - p.x)).f;
  }

  // Parameters [t0, t1] of the part of segment p->q inside a convex polygon
  // (counterclockwise), or null. The boundary counts as outside.
  function clip(p, q, poly) {
    let t0 = 0, t1 = 1;
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length];
      const len = Math.hypot(b.x - a.x, b.y - a.y);
      const nx = (b.y - a.y) / len, ny = -(b.x - a.x) / len; // outward
      const dist = nx * (p.x - a.x) + ny * (p.y - a.y) + 1e-6;
      const rate = nx * (q.x - p.x) + ny * (q.y - p.y);
      if (Math.abs(rate) < 1e-12) { if (dist >= 0) return null; continue; }
      const t = -dist / rate;
      if (rate > 0) t1 = Math.min(t1, t); else t0 = Math.max(t0, t);
      if (t0 >= t1) return null;
    }
    return [t0, t1];
  }

  // Is the straight glide from p at altitude z to q above ground and obstacles?
  function clear(obstacles, margin, p, z, q, dz) {
    if (z - dz < -1e-6) return false;
    return obstacles.every((o) => {
      const c = clip(p, q, o.poly);
      return !c || z - c[1] * dz >= o.h + margin - 1e-3;
    });
  }

  // Points on the obstacle outlines that are reached at exactly the height of
  // the obstacle, where a glide can start to pass over a part of it.
  function crossings(ac, wind, obstacles, margin, p, z) {
    const out = [];
    for (const o of obstacles) {
      const drop = z - o.h - margin;
      if (drop <= 0) continue;
      o.poly.forEach((a, i) => {
        const b = o.poly[(i + 1) % o.poly.length];
        const at = (t) => ({ x: a.x + t * (b.x - a.x), y: a.y + t * (b.y - a.y) });
        const g = (t) => loss(ac, wind, p, at(t)) - drop;
        let prev = g(0);
        for (let j = 1; j <= 8; j++) {
          const cur = g(j / 8);
          if ((prev < 0) !== (cur < 0)) {
            let lo = (j - 1) / 8, hi = j / 8;
            for (let it = 0; it < 30; it++) {
              const mid = (lo + hi) / 2;
              if ((g(mid) < 0) === (prev < 0)) lo = mid; else hi = mid;
            }
            out.push(at(prev < 0 ? lo : hi));
          }
          prev = cur;
        }
      });
    }
    return out;
  }

  // A* search (the paper's Algorithm 1) over straight glides. Returns the list
  // of waypoints with their altitudes, or null.
  function plan(ac, wind, obstacles, margin, start, z0, goal, maxNodes = 600) {
    const key = (p) => Math.round(p.x) + ',' + Math.round(p.y);
    const first = { p: start, g: 0, parent: null };
    first.f = loss(ac, wind, start, goal);
    const open = new Map([[key(start), first]]), done = new Set();
    let expanded = 0;
    while (open.size && expanded < maxNodes) {
      let node = null;
      for (const n of open.values()) if (!node || n.f < node.f) node = n;
      if (node.f > z0 + 1e-6) return null;
      if (node.p === goal) {
        const path = [];
        for (let n = node; n; n = n.parent) path.unshift({ x: n.p.x, y: n.p.y, z: z0 - n.g });
        return { path, loss: node.g, expanded };
      }
      open.delete(key(node.p)); done.add(key(node.p)); expanded++;
      const z = z0 - node.g;
      const next = [goal, ...obstacles.flatMap((o) => o.poly), ...crossings(ac, wind, obstacles, margin, node.p, z)];
      for (const q of next) {
        const k = key(q);
        if (done.has(k)) continue;
        const dz = loss(ac, wind, node.p, q), g = node.g + dz;
        const old = open.get(k);
        if (old && old.g <= g) continue;
        const h = loss(ac, wind, q, goal);
        if (g + h > z0 + 1e-6 || !clear(obstacles, margin, node.p, z, q, dz)) continue;
        open.set(k, { p: q, g, f: g + h, parent: node });
      }
    }
    return null;
  }

  // Legs of a path and the estimate of the turns between them, Eq. (15) with a
  // 45 degree bank and airspeeds in the energy term.
  function legs(ac, wind, path, bank = Math.PI / 4) {
    const out = [];
    for (let i = 1; i < path.length; i++) {
      const a = path[i - 1], b = path[i];
      const course = Math.atan2(b.y - a.y, b.x - a.x), s = best(ac, wind, course);
      const vg = Math.sqrt(s.v * s.v - s.perp * s.perp) + s.par;
      const heading = Math.atan2(vg * Math.sin(course) - wind.y, vg * Math.cos(course) - wind.x);
      const leg = { length: Math.hypot(b.x - a.x, b.y - a.y), v: s.v, vg, course, heading, loss: a.z - b.z, turnLoss: 0, turn: 0 };
      if (out.length) {
        const prev = out[out.length - 1];
        leg.turn = Math.atan2(Math.sin(heading - prev.heading), Math.cos(heading - prev.heading));
        leg.turnLoss = (ac.vStall ** 4 + ac.v0 ** 4) * Math.abs(leg.turn) / (ac.e * ac.v0 ** 2 * G * Math.sin(2 * bank))
          + (s.v * s.v - prev.v * prev.v) / (2 * G);
      }
      out.push(leg);
    }
    return out;
  }

  // Distance reached by one straight glide along the ground track angle course.
  function reach(ac, wind, obstacles, margin, start, z, course) {
    const f = best(ac, wind, course).f;
    if (!isFinite(f)) return 0;
    const far = z / f, q = { x: start.x + far * Math.cos(course), y: start.y + far * Math.sin(course) };
    let d = far;
    for (const o of obstacles) {
      const c = clip(start, q, o.poly);
      if (!c) continue;
      const top = o.h + margin, t0 = c[0] * far, t1 = c[1] * far;
      if (z - f * t1 >= top) continue;
      d = Math.min(d, Math.max(t0, (z - top) / f));
    }
    return d;
  }

  return { CESSNA, G, aircraft, slope, best, loss, clip, clear, crossings, plan, legs, reach };
})();

if (typeof module !== 'undefined') module.exports = EngineOut;
