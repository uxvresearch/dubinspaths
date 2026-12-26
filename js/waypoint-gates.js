// Lower bound on the length of a Dubins path among circular obstacles using
// gates. No DOM access. Needs dubins-core.js, free-heading.js, and
// dubins-interval.js.
//
// Method (G*): S. G. Manyam, A. Nayak, and S. Rathinam, "G*: A new approach to
// bounding curvature constrained shortest paths through Dubins gates,"
// Robotics: Science and Systems, 2023. doi:10.15607/RSS.2023.XIX.059
// Code by the authors: https://github.com/nykabhishek/G-star
// This file was written for dubinspaths.com and does not use that code.

const WaypointGates = (() => {
  const TAU = 2 * Math.PI;
  const DEFAULTS = {
    tauI: 0.2, tauP: 0.2, tauTheta: 15 * Math.PI / 180, sectors: 3,
    spacing: 0.2, minSector: 5 * Math.PI / 180, maxIterations: 60, maxGates: 240,
  };

  // Vertical offsets h = y(end) - y(start) at which the shortest interval path
  // over a range of h can reach its minimum: points where a straight segment is
  // perpendicular to the gates, where a path type starts or stops to exist, and
  // where a free heading reaches a bound of its sector.
  function criticalOffsets(dx, first, second, r) {
    const out = [0];
    const ends = (iv) => (iv.width < 1e-12 ? [iv.lo] : [iv.lo, iv.lo + iv.width]);
    const b1 = ends(first), b2 = ends(second);
    const all1 = [...b1, 0, Math.PI], all2 = [...b2, 0, Math.PI];
    const roots = (base, x, radius) => {
      if (Math.abs(x) <= radius) {
        const s = Math.sqrt(radius * radius - x * x);
        out.push(base + s, base - s);
      }
    };
    for (const s1 of [1, -1]) {
      for (const t1 of all1) {
        for (const s2 of [1, -1]) {
          for (const t2 of all2) {
            const base = r * (s1 * Math.cos(t1) - s2 * Math.cos(t2));
            out.push(base, base + 2 * r, base - 2 * r);
          }
        }
      }
      for (const t1 of b1) {
        // Two turns with a free final heading.
        for (const k of [1, 3]) roots(s1 * r * Math.cos(t1), dx + s1 * r * Math.sin(t1), k * r);
        // A single arc.
        const u = Math.sin(t1) + s1 * dx / r;
        if (Math.abs(u) <= 1) {
          for (const t2 of [Math.asin(u), Math.PI - Math.asin(u)]) out.push(s1 * r * (Math.cos(t1) - Math.cos(t2)));
        }
        for (const s2 of [1, -1]) {
          for (const t2 of b2) {
            const base = r * (s1 * Math.cos(t1) - s2 * Math.cos(t2));
            const x = dx - s2 * r * Math.sin(t2) + s1 * r * Math.sin(t1);
            roots(base, x, 2 * r);
            roots(base, x, 4 * r);
          }
        }
        // Arc then straight line, and straight line then arc.
        for (const t2 of b2) {
          if (Math.abs(Math.cos(t2)) > 1e-9) {
            const l = (dx - s1 * r * (Math.sin(t2) - Math.sin(t1))) / Math.cos(t2);
            if (l >= 0) out.push(s1 * r * (Math.cos(t1) - Math.cos(t2)) + l * Math.sin(t2));
          }
          if (Math.abs(Math.cos(t1)) > 1e-9) {
            const l = (dx - s1 * r * (Math.sin(t2) - Math.sin(t1))) / Math.cos(t1);
            if (l >= 0) out.push(l * Math.sin(t1) + s1 * r * (Math.cos(t1) - Math.cos(t2)));
          }
        }
      }
      for (const t2 of b2) {
        for (const k of [1, 3]) roots(-s1 * r * Math.cos(t2), dx - s1 * r * Math.sin(t2), k * r);
        const u = Math.sin(t2) - s1 * dx / r;
        if (Math.abs(u) <= 1) {
          for (const t1 of [Math.asin(u), Math.PI - Math.asin(u)]) out.push(s1 * r * (Math.cos(t1) - Math.cos(t2)));
        }
      }
    }
    for (const t of [...b1, ...b2]) if (Math.abs(Math.cos(t)) > 1e-9) out.push(dx * Math.tan(t));
    return out;
  }

  // Dubins gate problem for two vertical gates {x, y0, y1, th: {lo, width}}
  // with a.x < b.x. The length depends on the positions only through the
  // offset h, so the minimization over two positions is one-dimensional.
  // Returns the shortest interval path with its offset h.
  function gateCost(a, b, r) {
    const dx = b.x - a.x, lo = b.y0 - a.y1, hi = b.y1 - a.y0;
    let best = null;
    const tried = new Set();
    const evaluate = (h) => {
      if (h < lo - 1e-12 || h > hi + 1e-12) return Infinity;
      const value = Math.min(hi, Math.max(lo, h));
      const c = DubinsInterval.candidates({ x: 0, y: 0 }, { x: dx, y: value }, a.th, b.th, r)[0];
      if (!c) return Infinity;
      if (!best || c.length < best.length - 1e-12) best = { ...c, h: value };
      return c.length;
    };
    const once = (h) => {
      const key = Math.round(h * 1e8);
      if (!tried.has(key)) { tried.add(key); evaluate(h); }
    };
    once(lo); once(hi);
    if (hi - lo > 1e-12) {
      // The length can jump at a critical offset, so both sides are evaluated.
      for (const h of criticalOffsets(dx, a.th, b.th, r)) {
        if (h > lo - 1e-6 && h < hi + 1e-6) { once(h); once(h - 2e-7); once(h + 2e-7); }
      }
      // A coarse search with refinement is added as a check on the list above.
      const n = 16, step = (hi - lo) / n, values = [];
      for (let i = 0; i <= n; i++) values.push(evaluate(lo + i * step));
      for (let i = 0; i <= n; i++) {
        if (values[i] > (values[i - 1] ?? Infinity) || values[i] > (values[i + 1] ?? Infinity)) continue;
        if (values[i] > best.length + step) continue;
        let p = Math.max(lo, lo + (i - 1) * step), q = Math.min(hi, lo + (i + 1) * step);
        for (let k = 0; k < 24; k++) {
          const m1 = p + (q - p) / 3, m2 = q - (q - p) / 3;
          if (evaluate(m1) <= evaluate(m2)) q = m2; else p = m1;
        }
      }
    }
    return best;
  }

  // Parts of the vertical line at x that are outside every disc.
  function freeSegments(x, discs, yMin, yMax) {
    let free = [[yMin, yMax]];
    for (const d of discs) {
      const u = x - d.x;
      if (Math.abs(u) >= d.radius) continue;
      const s = Math.sqrt(d.radius * d.radius - u * u), a = d.y - s, b = d.y + s;
      free = free.flatMap(([p, q]) => [[p, Math.min(q, a)], [Math.max(p, b), q]].filter(([c, e]) => e - c > 1e-6));
    }
    return free;
  }

  // Iterative solver. problem: {start: {x, y, th}, goal: {x, y, th}, discs:
  // [{x, y, radius}], r, yMin, yMax}. Each call of step() performs one
  // iteration of G* and returns a record of it, or null when finished.
  function solver(problem, options = {}) {
    const opt = { ...DEFAULTS, ...options };
    const { start, goal, discs, r, yMin, yMax } = problem;
    let ids = 0;
    const gate = (x, y0, y1, lo, width, seg) => ({ id: ids++, x, y0, y1, th: { lo, width }, seg });
    const first = gate(start.x, start.y, start.y, start.th, 0, 0);
    const last = gate(goal.x, goal.y, goal.y, goal.th, 0, 0);
    const layers = [{ x: start.x, gates: [first] }, { x: goal.x, gates: [last] }];
    const cache = new Map();
    let segIds = 1, finished = false, status = '', count = 0;

    // Shortest path in the layered graph. An edge that has not been solved is
    // given the straight-line distance, which does not exceed its true length,
    // and it is solved only if it lies on the current shortest path.
    function leastCost() {
      for (;;) {
        let prev = new Map([[first, { cost: 0, from: null }]]);
        const maps = [prev];
        for (let k = 1; k < layers.length; k++) {
          const next = new Map();
          for (const b of layers[k].gates) {
            let best = { cost: Infinity, from: null };
            for (const a of layers[k - 1].gates) {
              const c = prev.get(a);
              if (!c || c.cost === Infinity) continue;
              const known = cache.get(a.id + ':' + b.id);
              const cost = c.cost + (known ? known.length
                : Math.hypot(b.x - a.x, Math.max(0, b.y0 - a.y1, a.y0 - b.y1)));
              if (cost < best.cost) best = { cost, from: a };
            }
            next.set(b, best);
          }
          maps.push(next);
          prev = next;
        }
        const end = prev.get(last);
        if (!end || end.cost === Infinity) return null;
        const gates = [last];
        for (let k = layers.length - 1; k > 0; k--) gates.unshift(maps[k].get(gates[0]).from);
        let solved = true;
        for (let k = 0; k + 1 < gates.length; k++) {
          const key = gates[k].id + ':' + gates[k + 1].id;
          if (!cache.has(key)) { cache.set(key, gateCost(gates[k], gates[k + 1], r)); solved = false; }
        }
        if (solved) return { value: end.cost, gates };
      }
    }

    // Positions of the legs. A leg can be moved vertically while both ends stay
    // on their gates, so it is placed to start as close as possible to the end
    // of the previous leg.
    function place(gates) {
      let y = start.y;
      return gates.slice(0, -1).map((a, k) => {
        const b = gates[k + 1], c = cache.get(a.id + ':' + b.id);
        const lo = Math.max(a.y0, b.y0 - c.h), hi = Math.min(a.y1, b.y1 - c.h);
        const y0 = Math.min(Math.max(y, lo), Math.max(lo, hi));
        y = y0 + c.h;
        const pts = FreeHeading.sample({ x: a.x, y: y0, th: c.startHeading }, c.segments, r, 0.02);
        return { word: c.word, segments: c.segments, y0, y1: y, th0: c.startHeading, th1: c.goalHeading, pts };
      });
    }

    // Obstacle crossings, measured by chord length over the disc diameter.
    function crossings(legs) {
      const pts = legs.flatMap((l) => l.pts), out = [];
      for (const d of discs) {
        let entry = null, exit = null;
        const close = () => {
          if (entry) {
            const ratio = Math.hypot(exit.x - entry.x, exit.y - entry.y) / (2 * d.radius);
            out.push({ x: 0.5 * (entry.x + exit.x), ratio });
          }
          entry = null;
        };
        for (const p of pts) {
          if (Math.hypot(p.x - d.x, p.y - d.y) < d.radius - 1e-6) { entry = entry || p; exit = p; } else close();
        }
        close();
      }
      return out;
    }

    // Gaps in position and heading where the path passes through a gate.
    function jumps(gates, legs) {
      return legs.slice(1).map((leg, i) => {
        const g = gates[i + 1], arrive = legs[i];
        const rel = (t) => { const a = FreeHeading.mod(t - g.th.lo); return a > TAU - 1e-6 ? 0 : a; };
        return {
          gate: g, layer: i + 1, x: g.x, ya: arrive.y1, yd: leg.y0, tha: arrive.th1, thd: leg.th0,
          dy: Math.abs(arrive.y1 - leg.y0), dth: Math.abs(rel(arrive.th1) - rel(leg.th0)),
          middle: g.th.lo + 0.5 * (rel(arrive.th1) + rel(leg.th0)),
        };
      });
    }

    function addLine(x) {
      if (x <= start.x || x >= goal.x || layers.some((l) => Math.abs(l.x - x) < opt.spacing)) return 0;
      const gates = [];
      for (const [y0, y1] of freeSegments(x, discs, yMin, yMax)) {
        const seg = segIds++;
        for (let i = 0; i < opt.sectors; i++) gates.push(gate(x, y0, y1, i * TAU / opt.sectors, TAU / opt.sectors, seg));
      }
      let k = 0;
      while (layers[k].x < x) k++;
      layers.splice(k, 0, { x, gates });
      return 1;
    }

    function step() {
      if (finished) return null;
      const lines = layers.map((l) => ({ x: l.x, segments: l.gates.map((g) => [g.y0, g.y1]) })).slice(1, -1);
      const path = leastCost();
      if (!path) {
        finished = true;
        status = 'no path through the gates, since a vertical line has no free part';
        return { value: Infinity, legs: [], jumps: [], lines, gates: 0, status };
      }
      const legs = place(path.gates), cuts = crossings(legs).filter((c) => c.ratio > opt.tauI);
      const gaps = jumps(path.gates, legs);
      const bad = gaps.filter((j) => j.dy > opt.tauP || j.dth > opt.tauTheta);
      const record = {
        value: path.value, legs, jumps: gaps, lines, cuts: cuts.length,
        gates: layers.reduce((n, l) => n + l.gates.length, 0) - 2,
      };
      count++;

      // Refinement of the graph for the next iteration.
      let changes = 0;
      if (record.gates < opt.maxGates) {
        for (const j of bad) {
          const layer = layers.find((l) => l.gates.includes(j.gate));
          if (!layer) continue;
          const g = j.gate;
          if (j.dy > opt.tauP && g.y1 - g.y0 > opt.tauP) {
            const mid = 0.5 * (g.y0 + g.y1), low = segIds++, high = segIds++;
            layer.gates = layer.gates.flatMap((q) => (q.seg !== g.seg ? [q] : [
              gate(q.x, q.y0, mid, q.th.lo, q.th.width, low), gate(q.x, mid, q.y1, q.th.lo, q.th.width, high)]));
            changes++;
          } else if (j.dth > opt.tauTheta && g.th.width > opt.minSector) {
            const at = layer.gates.indexOf(g), a = j.middle - g.th.lo;
            layer.gates.splice(at, 1, gate(g.x, g.y0, g.y1, g.th.lo, a, g.seg),
              gate(g.x, g.y0, g.y1, j.middle, g.th.width - a, g.seg));
            changes++;
          }
        }
        for (const c of cuts) changes += addLine(c.x);
      }
      if (!changes) {
        finished = true;
        status = !cuts.length && !bad.length ? 'the tolerances are met'
          : record.gates >= opt.maxGates ? 'the limit on the number of gates was reached'
            : 'no further gate can be added';
      } else if (count >= opt.maxIterations) {
        finished = true;
        status = 'the limit on the number of iterations was reached';
      }
      record.status = status;
      return record;
    }

    return { step, done: () => finished, gateCost: (a, b) => gateCost(a, b, r) };
  }

  return { DEFAULTS, gateCost, criticalOffsets, freeSegments, solver };
})();

if (typeof module !== 'undefined') module.exports = WaypointGates;
