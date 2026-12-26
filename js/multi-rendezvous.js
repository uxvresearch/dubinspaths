// Minimum-time rendezvous of several Dubins cars at one destination with equally
// spaced arrival headings. No DOM access. Needs dubins-core.js,
// cooperative-timing.js, and prescribed-length.js.
//
// Problem: A. Bhatia and E. Frazzoli, "Decentralized algorithm for minimum-time
// rendezvous of Dubins vehicles," American Control Conference, 2008. The
// search below is centralized and was written for dubinspaths.com.
// It is not the authors' decentralized algorithm.

const Rendezvous = (() => {
  const TAU = 2 * Math.PI, TOL = 1e-9, PHI = (Math.sqrt(5) - 1) / 2;

  function permutations(n) {
    if (n === 1) return [[0]];
    const out = [];
    for (const p of permutations(n - 1)) {
      for (let i = 0; i <= p.length; i++) out.push([...p.slice(0, i), n - 1, ...p.slice(i)]);
    }
    return out;
  }

  // Smallest length that is attainable for every vehicle (all speeds are 1).
  function commonTime(sets) {
    let T = Math.max(...sets.map((s) => s.lm));
    for (let changed = true; changed;) {
      changed = false;
      for (const { intervals } of sets) {
        if (intervals.length > 1 && T > intervals[0][1] + TOL && T < intervals[1][0] - TOL) {
          T = intervals[1][0]; changed = true;
        }
      }
    }
    return T;
  }

  const goal = (dest, th) => ({ x: dest.x, y: dest.y, th });

  // Best assignment of vehicles to arrival headings phi + 2*pi*j/n.
  function evaluate(vehicles, dest, r, phi, orders) {
    const n = vehicles.length;
    const table = vehicles.map((v) => Array.from({ length: n },
      (_, j) => PrescribedLength.attainable(v, goal(dest, phi + TAU * j / n), r)));
    let best = null;
    for (const slots of orders) {
      const T = commonTime(slots.map((j, i) => table[i][j]));
      if (!best || T < best.T - 1e-12) best = { T, slots, phi };
    }
    return best;
  }

  // mode "best": every assignment is checked. mode "fixed": vehicle i arrives
  // with heading phi + 2*pi*i/n. step is the grid spacing of phi in radians.
  function solve(vehicles, dest, r, { mode = 'best', step = Math.PI / 180 } = {}) {
    const n = vehicles.length;
    const orders = mode === 'best' ? permutations(n) : [vehicles.map((_, i) => i)];
    const range = mode === 'best' ? TAU / n : TAU;
    const m = Math.ceil(range / step), h = range / m;
    const grid = Array.from({ length: m }, (_, a) => evaluate(vehicles, dest, r, a * h, orders));
    const sorted = grid.slice().sort((a, b) => a.T - b.T);
    let best = sorted[0];
    const f = (phi) => {
      const e = evaluate(vehicles, dest, r, phi, orders);
      if (e.T < best.T) best = e;
      return e.T;
    };
    for (const seed of sorted.slice(0, 5)) {
      let a = seed.phi - h, b = seed.phi + h, x = b - PHI * (b - a), y = a + PHI * (b - a), fx = f(x), fy = f(y);
      while (b - a > 1e-8) {
        if (fx < fy) { b = y; y = x; fy = fx; x = b - PHI * (b - a); fx = f(x); }
        else { a = x; x = y; fx = fy; y = a + PHI * (b - a); fy = f(y); }
      }
    }
    const headings = best.slots.map((j) => DubinsCore.mod2pi(best.phi + TAU * j / n));
    const paths = vehicles.map((v, i) => PrescribedLength.path(v, goal(dest, headings[i]), r, best.T));
    const shortest = vehicles.map((v, i) => PrescribedLength.shortest(v, goal(dest, headings[i]), r).length);
    const far = vehicles.every((v) => Math.hypot(v.x - dest.x, v.y - dest.y) >= 4 * r);
    return { time: best.T, phi: best.phi, slots: best.slots, headings, paths, shortest, far };
  }

  return { permutations, commonTime, evaluate, solve };
})();

if (typeof module !== 'undefined') module.exports = Rendezvous;
