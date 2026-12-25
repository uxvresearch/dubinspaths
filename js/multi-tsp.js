// Heuristic for the multi-vehicle Dubins traveling salesman problem (no DOM
// code). Requires DubinsCore (js/dubins-core.js) and DubinsTSP
// (js/dubins-tsp.js). Vehicle k starts and ends at depot k mod D. A route is
// an array of node indices whose first entry is the depot; nodes are numbered
// with the depots first and then the targets.
// Problem: Nayak and Rathinam, Sensors, 2023 (one depot, longest tour). The
// search below is simpler than the one in that paper.

const MultiTSP = (() => {
  const K = 8; // headings per node

  function problem(depots, targets, vehicles, r, objective) {
    const sets = DubinsTSP.samples(depots.concat(targets), K);
    const table = DubinsTSP.lengthTable(sets, r);
    const cache = new Map();
    const length = (route) => {
      if (route.length < 2) return 0;
      const key = route.join();
      let v = cache.get(key);
      if (v === undefined) {
        v = DubinsTSP.bestHeadings(sets, table, route).length;
        cache.set(key, v);
      }
      return v;
    };
    // For the longest-tour objective, a small multiple of the total length
    // breaks ties between solutions with the same longest tour.
    const score = (lengths) => {
      const total = lengths.reduce((a, b) => a + b, 0);
      return objective === 'max' ? Math.max(...lengths) + 1e-3 * total : total;
    };
    const home = Array.from({ length: vehicles }, (_, k) => k % depots.length);
    return { sets, table, length, score, home, nd: depots.length, nt: targets.length, r };
  }

  const insert = (route, k, t) => route.slice(0, k).concat(t, route.slice(k));

  // Insert the targets one at a time, each where the objective grows least.
  function construct(P, order) {
    const routes = P.home.map((d) => [d]), lengths = routes.map(() => 0);
    for (const t of order) {
      let best = Infinity, pick = null;
      for (let v = 0; v < routes.length; v++) {
        const old = lengths[v];
        for (let k = 1; k <= routes[v].length; k++) {
          const cand = insert(routes[v], k, t);
          lengths[v] = P.length(cand);
          const s = P.score(lengths);
          if (s < best) { best = s; pick = { v, cand, len: lengths[v] }; }
        }
        lengths[v] = old;
      }
      routes[pick.v] = pick.cand;
      lengths[pick.v] = pick.len;
    }
    return { routes, lengths };
  }

  // Candidate changes, each given as a list of [vehicle, new route] pairs:
  // move one target, exchange two targets, or reverse part of a route.
  function* moves(routes) {
    const m = routes.length;
    for (let a = 0; a < m; a++) {
      for (let i = 1; i < routes[a].length; i++) {
        const t = routes[a][i], rest = routes[a].filter((_, j) => j !== i);
        for (let b = 0; b < m; b++) {
          const into = a === b ? rest : routes[b];
          for (let k = 1; k <= into.length; k++) {
            if (a === b) { if (k !== i) yield [[a, insert(rest, k, t)]]; }
            else yield [[a, rest], [b, insert(into, k, t)]];
          }
        }
        for (let b = a + 1; b < m; b++) {
          for (let j = 1; j < routes[b].length; j++) {
            const x = routes[a].slice(), y = routes[b].slice();
            x[i] = routes[b][j];
            y[j] = t;
            yield [[a, x], [b, y]];
          }
        }
        for (let j = i + 1; j < routes[a].length; j++) {
          const x = routes[a].slice(0, i).concat(routes[a].slice(i, j + 1).reverse(), routes[a].slice(j + 1));
          yield [[a, x]];
        }
      }
    }
  }

  // Accept the first change that lowers the objective until none remains.
  function improve(P, sol) {
    let { routes, lengths } = sol, cur = P.score(lengths), changed = true;
    while (changed) {
      changed = false;
      for (const move of moves(routes)) {
        const L = lengths.slice();
        for (const [v, route] of move) L[v] = P.length(route);
        const s = P.score(L);
        if (s < cur - 1e-9) {
          routes = routes.slice();
          for (const [v, route] of move) routes[v] = route;
          lengths = L;
          cur = s;
          changed = true;
          break;
        }
      }
    }
    return { routes, lengths, score: cur };
  }

  // Configurations of each route for the best headings.
  function finish(P, sol) {
    const tours = sol.routes.map((route) => (route.length < 2 ? [] : DubinsTSP.bestHeadings(P.sets, P.table, route).configs));
    const lengths = sol.routes.map(P.length);
    return { routes: sol.routes, tours, lengths, total: lengths.reduce((a, b) => a + b, 0), longest: Math.max(...lengths) };
  }

  // Best of several insertion orders (farthest from the depots first, then
  // seeded random orders), each followed by the local search. Additional
  // starting route sets can be passed in extra.
  function solve(depots, targets, vehicles, r, objective = 'max', starts = 6, extra = []) {
    const P = problem(depots, targets, vehicles, r, objective);
    const ids = targets.map((_, i) => P.nd + i);
    const far = (t) => Math.min(...depots.map((d) => Math.hypot(targets[t - P.nd].x - d.x, targets[t - P.nd].y - d.y)));
    let seed = 1;
    const random = () => (seed = (seed * 48271) % 2147483647) / 2147483647;
    let best = null;
    const consider = (start) => {
      const sol = improve(P, start);
      if (!best || sol.score < best.score) best = sol;
    };
    for (let s = 0; s < starts; s++) {
      const order = ids.slice();
      if (s === 0) order.sort((a, b) => far(b) - far(a));
      else {
        for (let i = order.length - 1; i > 0; i--) {
          const j = Math.floor(random() * (i + 1));
          [order[i], order[j]] = [order[j], order[i]];
        }
      }
      consider(construct(P, order));
    }
    for (const routes of extra) consider({ routes, lengths: routes.map(P.length) });
    return finish(P, best);
  }

  // Headings only, for routes that are already fixed (used while dragging).
  function reheading(depots, targets, routes, r) {
    const P = problem(depots, targets, routes.length, r, 'max');
    return finish(P, { routes });
  }

  return { solve, reheading };
})();
