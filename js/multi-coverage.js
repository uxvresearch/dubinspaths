// Coverage of a rectangle by several Dubins cars. No DOM access. Needs
// dubins-core.js.
//
// Methods DCRC and DCAC: N. Karapetyan, J. Moulton, J. S. Lewis, A. Quattrini
// Li, J. M. O'Kane, and I. Rekleitis, "Multi-robot Dubins coverage with
// autonomous surface vehicles," IEEE ICRA, 2018, arXiv:1808.02552. This is a
// simplified version written for dubinspaths.com. It is not the authors' code.

const MultiCoverage = (() => {
  const HALF_PI = Math.PI / 2;

  // Vertical passes across the rectangle {x0, y0, w, h}, spaced at most s.
  function passes({ x0, y0, w, h }, s) {
    const n = Math.max(1, Math.ceil(w / s - 1e-9)), d = w / n;
    return Array.from({ length: n }, (_, i) => ({ x: x0 + (i + 0.5) * d, y0, y1: y0 + h }));
  }

  // Configurations at the two ends of pass p. dir 0 is up, dir 1 is down.
  const entry = (p, dir) => ({ x: p.x, y: dir ? p.y1 : p.y0, th: dir ? -HALF_PI : HALF_PI });
  const exit = (p, dir) => ({ x: p.x, y: dir ? p.y0 : p.y1, th: dir ? -HALF_PI : HALF_PI });

  // Dubins lengths between the start and the passes.
  function tables(list, start, r) {
    const len = (a, b) => DubinsCore.shortestPath(a, b, r).length;
    return {
      list, start, r,
      out: list.map((p) => [0, 1].map((d) => len(start, entry(p, d)))),
      back: list.map((p) => [0, 1].map((d) => len(exit(p, d), start))),
      turn: list.map((p, i) => [0, 1].map((d) => list.map((q, j) => [0, 1].map((e) => (i === j ? 0 : len(exit(p, d), entry(q, e))))))),
    };
  }

  // Best pass directions for a given order (dynamic program). cum[m] is the
  // length from the start to the end of the m-th pass.
  function route(t, order) {
    if (!order.length) return { order: [], dirs: [], length: 0, cum: [] };
    const L = order.map((i) => t.list[i].y1 - t.list[i].y0);
    let a = t.out[order[0]][0] + L[0], b = t.out[order[0]][1] + L[0];
    const from = [];
    for (let m = 1; m < order.length; m++) {
      const u = t.turn[order[m - 1]], j = order[m];
      const a0 = a + u[0][j][0], a1 = b + u[1][j][0], b0 = a + u[0][j][1], b1 = b + u[1][j][1];
      from.push([a0 <= a1 ? 0 : 1, b0 <= b1 ? 0 : 1]);
      a = Math.min(a0, a1) + L[m]; b = Math.min(b0, b1) + L[m];
    }
    const last = order[order.length - 1];
    const ea = a + t.back[last][0], eb = b + t.back[last][1];
    const dirs = [ea <= eb ? 0 : 1];
    for (let m = from.length - 1; m >= 0; m--) dirs.unshift(from[m][dirs[0]]);
    let total = t.out[order[0]][dirs[0]] + L[0];
    const cum = [total];
    for (let m = 1; m < order.length; m++) {
      total += t.turn[order[m - 1]][dirs[m - 1]][order[m]][dirs[m]] + L[m];
      cum.push(total);
    }
    return { order: order.slice(), dirs, length: Math.min(ea, eb), cum };
  }

  // Reverse pieces of the order and move short pieces while the length drops.
  function improve(t, order) {
    let best = route(t, order);
    const n = order.length;
    const attempt = (o) => {
      const c = route(t, o);
      if (c.length < best.length - 1e-9) { best = c; return true; }
      return false;
    };
    for (let changed = true; changed;) {
      changed = false;
      for (let i = 0; i < n; i++) {
        for (let j = i + 1; j < n; j++) {
          const o = best.order;
          if (attempt([...o.slice(0, i), ...o.slice(i, j + 1).reverse(), ...o.slice(j + 1)])) changed = true;
        }
      }
      for (let size = 1; size <= 3; size++) {
        for (let i = 0; i + size <= n; i++) {
          for (let j = 0; j <= n - size; j++) {
            if (j === i) continue;
            const o = best.order, rest = [...o.slice(0, i), ...o.slice(i + size)];
            if (attempt([...rest.slice(0, j), ...o.slice(i, i + size), ...rest.slice(j)])) changed = true;
          }
        }
      }
    }
    return best;
  }

  // Heuristic single-vehicle tour over the passes with the given indices.
  function tour(t, ids) {
    if (!ids.length) return route(t, []);
    const seeds = [];
    // Sweeps that skip passes, which gives room for wide turns.
    for (let skip = 1; skip <= Math.min(6, ids.length); skip++) {
      const o = [];
      for (let c = 0; c < skip; c++) {
        const group = ids.filter((_, i) => i % skip === c);
        o.push(...(c % 2 ? group.reverse() : group));
      }
      seeds.push(o, o.slice().reverse());
    }
    let best = null;
    const ranked = seeds.map((o) => route(t, o)).sort((a, b) => a.length - b.length);
    for (const s of ranked.slice(0, 4)) {
      const c = improve(t, s.order);
      if (!best || c.length < best.length) best = c;
    }
    return best;
  }

  const dist = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
  const middle = (p) => ({ x: p.x, y: (p.y0 + p.y1) / 2 });

  // DCRC: one tour over all passes is cut into k consecutive pieces.
  function dcrc(t, k) {
    const all = tour(t, t.list.map((_, i) => i));
    const cmax = Math.max(...t.list.map((p) => dist(t.start, middle(p))));
    const routes = [];
    let m = 0;
    for (let i = 1; i <= k; i++) {
      const limit = (all.length - 2 * cmax) * i / k + cmax, from = m;
      while (m < all.order.length && (i === k || all.cum[m] <= limit)) m++;
      routes.push(route(t, all.order.slice(from, m)));
    }
    return { routes, single: all };
  }

  // DCAC: the passes are grouped first, and then each group gets its own tour.
  function dcac(t, k) {
    const n = t.list.length;
    const cost = (i, j) => { // estimate for passes i to j-1
      if (i === j) return 0;
      let v = dist(t.start, middle(t.list[i])) + dist(middle(t.list[j - 1]), t.start);
      for (let m = i; m < j; m++) v += t.list[m].y1 - t.list[m].y0 + (m > i ? dist(middle(t.list[m - 1]), middle(t.list[m])) : 0);
      return v;
    };
    // Smallest possible maximum estimate over k consecutive groups.
    let value = Array.from({ length: n + 1 }, (_, j) => cost(0, j));
    const cuts = [];
    for (let g = 1; g < k; g++) {
      const next = [], cut = [];
      for (let j = 0; j <= n; j++) {
        let best = Infinity, at = 0;
        for (let i = 0; i <= j; i++) {
          const v = Math.max(value[i], cost(i, j));
          if (v < best - 1e-12) { best = v; at = i; }
        }
        next.push(best); cut.push(at);
      }
      value = next; cuts.push(cut);
    }
    const bounds = [n];
    for (let g = cuts.length - 1; g >= 0; g--) bounds.unshift(cuts[g][bounds[0]]);
    bounds.unshift(0);
    const ids = t.list.map((_, i) => i);
    const routes = bounds.slice(1).map((end, g) => tour(t, ids.slice(bounds[g], end)));
    return { routes, single: tour(t, ids) };
  }

  function plan({ rect, s, r, k, start, method }) {
    const t = tables(passes(rect, s), start, r);
    const out = method === 'dcac' ? dcac(t, k) : dcrc(t, k);
    return { passes: t.list, ...out, max: Math.max(...out.routes.map((c) => c.length)), ideal: out.single.length / k };
  }

  // Sampled points of one route, split into passes and transits.
  function legs(list, start, r, c) {
    const out = [];
    let p = start;
    const transit = (q) => {
      const best = DubinsCore.shortestPath(p, q, r);
      out.push({ covering: false, points: DubinsCore.samplePath(p, best.word, best.tpq, r, 0.05) });
    };
    c.order.forEach((i, m) => {
      const a = entry(list[i], c.dirs[m]), b = exit(list[i], c.dirs[m]);
      transit(a);
      out.push({ covering: true, points: [a, b] });
      p = b;
    });
    if (c.order.length) transit(start);
    return out;
  }

  return { passes, entry, exit, tables, route, tour, dcrc, dcac, plan, legs };
})();

if (typeof module !== 'undefined') module.exports = MultiCoverage;
