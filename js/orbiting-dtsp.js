// Orbiting Dubins TSP (ODTSP) solver with no DOM access. Requires dubins-core.js.
//
// Reference: A. Wolek, J. McMahon, B. R. Dzikowicz, and B. H. Houston,
// Autonomous Robots 45(1), 31-49, 2021, doi:10.1007/s10514-020-09946-5.
// The authors' C++ code is at https://github.com/robotics-uncc/ODTSP
// This file was written for this site. The combinatorial problems that the
// paper solves with LKH and GLKH are solved here by an exact dynamic program
// over the entry states (for a fixed visiting order) and a seeded local search
// over the visiting order, which is not guaranteed to find the best order.
//
// Frame: x to the right, y up, angles counterclockwise from the x axis.
// The flow-relative speed is one, so that without a current time equals length.

const OrbitingDTSP = (() => {
  const TWO_PI = 2 * Math.PI;
  const mod = (a) => ((a % TWO_PI) + TWO_PI) % TWO_PI;
  const dist = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
  const angDist = (a, b) => { const d = mod(a - b); return Math.min(d, TWO_PI - d); };

  // Seeded generator (mulberry32) so that results are reproducible.
  function rng(seed) {
    let a = seed >>> 0;
    return () => {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // Speed over ground along course chi in a current of magnitude eps < 1.
  function groundSpeed(chi, eps, dir) {
    const s = eps * Math.sin(dir - chi);
    return eps * Math.cos(dir - chi) + Math.sqrt(1 - s * s);
  }
  // Heading that holds course chi (Eq. 29 of the paper).
  function heading(chi, eps, dir) { return chi - Math.asin(eps * Math.sin(dir - chi)); }

  // Travel time along an arc of radius r whose course goes from chi0 by dchi.
  function arcTime(chi0, dchi, r, p) {
    const len = r * Math.abs(dchi);
    if (!p.eps) return len;
    const n = Math.max(1, Math.ceil(Math.abs(dchi) / 0.2));
    let t = 0;
    for (let k = 0; k < n; k++) t += 1 / groundSpeed(chi0 + dchi * (k + 0.5) / n, p.eps, p.dir);
    return t * len / n;
  }

  // Time along the minimum-length Dubins path of turn radius r from a to b.
  function dubinsTime(a, b, r, p) {
    const best = DubinsCore.shortestPath(a, b, r);
    if (!p.eps) return best.length;
    let chi = a.th, t = 0;
    for (let i = 0; i < 3; i++) {
      const c = best.word[i], q = best.tpq[i];
      if (c === 'S') t += q * r / groundSpeed(chi, p.eps, p.dir);
      else { const d = (c === 'L' ? q : -q); t += arcTime(chi, d, r, p); chi += d; }
    }
    return t;
  }

  // ---------- sensing limits ----------

  // Inflated turn radius R(1+eps)^2 and reduced pointing limit phi - asin(eps).
  function limits(p) {
    const turn = p.R * (1 + p.eps) * (1 + p.eps);
    const phi = p.phi - Math.asin(p.eps);
    const rs = (p.smax - p.smin) / 2;
    const rphi = p.smax * Math.sin(phi) / (1 + Math.sin(phi));
    const single = Math.max(p.smin, turn);
    const feasible = single <= p.smax + 1e-12 && phi >= -1e-12;
    return { turn, phi, rmax: Math.max(0, Math.min(rs, rphi)), single, feasible };
  }

  // Smallest orbit radius that inspects targets within distance r of the center,
  // or null if none does. Range: rho - r >= smin and rho + r <= smax.
  // Pointing: r <= rho sin(phi).
  function orbitRadius(r, p, lim) {
    if (r > lim.rmax + 1e-9) return null;
    let rho = Math.max(lim.turn, p.smin + r);
    if (r > 1e-12) rho = Math.max(rho, r / Math.sin(lim.phi));
    return rho + r <= p.smax + 1e-9 ? rho : null;
  }

  // ---------- smallest enclosing circle and cliques ----------

  function circle2(a, b) { return { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, r: dist(a, b) / 2 }; }
  function circle3(a, b, c) {
    const d = 2 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if (Math.abs(d) < 1e-12) return null;
    const a2 = a.x * a.x + a.y * a.y, b2 = b.x * b.x + b.y * b.y, c2 = c.x * c.x + c.y * c.y;
    const o = {
      x: (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d,
      y: (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d,
    };
    o.r = dist(o, a);
    return o;
  }
  // Exact by enumeration of two- and three-point circles (small clusters only).
  function enclosingCircle(pts) {
    if (pts.length === 1) return { x: pts[0].x, y: pts[0].y, r: 0 };
    let best = null;
    const test = (c) => {
      if (c && (!best || c.r < best.r) && pts.every((q) => dist(c, q) <= c.r + 1e-9)) best = c;
    };
    for (let i = 0; i < pts.length; i++) {
      for (let j = i + 1; j < pts.length; j++) {
        test(circle2(pts[i], pts[j]));
        for (let k = j + 1; k < pts.length; k++) test(circle3(pts[i], pts[j], pts[k]));
      }
    }
    return best;
  }

  function maximalCliques(adj) {
    const out = [];
    (function bk(r, p, x) { // Bron-Kerbosch
      if (!p.length && !x.length) { out.push(r); return; }
      for (const v of p.slice()) {
        bk(r.concat(v), p.filter((u) => adj[v][u]), x.filter((u) => adj[v][u]));
        p = p.filter((u) => u !== v);
        x = x.concat(v);
      }
    })([], adj.map((_, i) => i), []);
    return out;
  }

  // MaxCluster (Algorithm 5): largest maximal cliques of the disk graph first.
  function maxClusterOrbits(targets, p) {
    const lim = limits(p), n = targets.length;
    const adj = targets.map((a, i) => targets.map((b, j) => i !== j && dist(a, b) <= 2 * lim.rmax));
    const bins = Array.from({ length: n + 1 }, () => []);
    maximalCliques(adj).forEach((c) => bins[c.length].push(c));
    const used = new Set(), orbits = [];
    for (let b = n; b >= 2; b--) {
      for (let k = 0; k < bins[b].length; k++) {
        const O = bins[b][k];
        if (!O.some((i) => used.has(i))) {
          const pts = O.map((i) => targets[i]);
          const c = enclosingCircle(pts);
          const rho = orbitRadius(c.r, p, lim);
          if (rho !== null) {
            orbits.push({ members: O.slice(), x: c.x, y: c.y, rho });
            O.forEach((i) => used.add(i));
          } else if (b > 2) { // drop the target farthest from the centroid
            const m = { x: pts.reduce((s, q) => s + q.x, 0) / b, y: pts.reduce((s, q) => s + q.y, 0) / b };
            let far = 0;
            pts.forEach((q, i) => { if (dist(q, m) > dist(pts[far], m)) far = i; });
            bins[b - 1].push(O.filter((_, i) => i !== far));
          }
        } else {
          const rest = O.filter((i) => !used.has(i));
          if (rest.length >= 2 && rest.length < b) bins[rest.length].push(rest);
        }
      }
    }
    targets.forEach((t, i) => {
      if (!used.has(i)) orbits.push({ members: [i], x: t.x, y: t.y, rho: lim.single });
    });
    return orbits;
  }

  function singleOrbits(targets, p) {
    const lim = limits(p);
    return targets.map((t, i) => ({ members: [i], x: t.x, y: t.y, rho: lim.single }));
  }

  // ---------- nodes ----------

  // One way to fly an orbit: entry polar angle xi and direction w (+1 is CCW).
  function orbitNode(o, xi, w, p) {
    const end = xi + w * p.theta;
    const at = (a) => ({ x: o.x + o.rho * Math.cos(a), y: o.y + o.rho * Math.sin(a), th: mod(a + w * Math.PI / 2) });
    return { xi, w, entry: at(xi), exit: at(end), time: arcTime(xi + w * Math.PI / 2, w * p.theta, o.rho, p) };
  }

  function orbitNodes(orbits, p) {
    return orbits.map((o) => {
      const list = [];
      for (let k = 0; k < p.ne; k++) {
        list.push(orbitNode(o, TWO_PI * k / p.ne, 1, p));
        list.push(orbitNode(o, TWO_PI * k / p.ne, -1, p));
      }
      return list;
    });
  }

  // cost[i][j][a][b]: time to fly node a of set i and then reach node b of set j.
  function costMatrix(nodes, turn, p) {
    return nodes.map((A, i) => nodes.map((B, j) => (i === j ? null :
      A.map((a) => Float64Array.from(B, (b) => a.time + dubinsTime(a.exit, b.entry, turn, p))))));
  }

  // ---------- generalized TSP ----------

  // Best choice of one node per set for a fixed cyclic order (layered DP).
  function bestNodes(order, C, sizes) {
    const n = order.length;
    let best = Infinity, choice = null;
    for (let s = 0; s < sizes[order[0]]; s++) {
      let cur = Float64Array.from(C[order[0]][order[1]][s]);
      const back = [];
      for (let k = 2; k < n; k++) {
        const M = C[order[k - 1]][order[k]], m = sizes[order[k]];
        const nxt = new Float64Array(m).fill(Infinity), bk = new Int32Array(m);
        for (let a = 0; a < cur.length; a++) {
          const row = M[a], v = cur[a];
          for (let b = 0; b < m; b++) {
            if (v + row[b] < nxt[b]) { nxt[b] = v + row[b]; bk[b] = a; }
          }
        }
        back.push(bk);
        cur = nxt;
      }
      const M = C[order[n - 1]][order[0]];
      for (let a = 0; a < cur.length; a++) {
        const total = cur[a] + M[a][s];
        if (total < best - 1e-12) {
          best = total;
          const c = new Array(n);
          c[0] = s;
          c[n - 1] = a;
          for (let k = n - 2; k >= 1; k--) c[k] = back[k - 1][c[k + 1]];
          choice = c;
        }
      }
    }
    return { cost: best, choice };
  }

  // Seeded local search (segment moves and reversals) from several orders.
  function searchOrder(n, evaluate, initial, rand, restarts) {
    const improve = (start) => {
      let order = start, cur = evaluate(order, Infinity), better = true;
      while (better) {
        better = false;
        for (let len = 1; len <= Math.min(3, n - 2); len++) {
          for (let i = 0; i + len <= n; i++) {
            for (let j = 0; j <= n - len; j++) {
              const seg = order.slice(i, i + len);
              const rest = order.slice(0, i).concat(order.slice(i + len));
              for (const s of len > 1 ? [seg, seg.slice().reverse()] : [seg]) {
                if (j === i && s === seg) continue;
                const cand = rest.slice(0, j).concat(s, rest.slice(j));
                const r = evaluate(cand, cur.cost - 1e-9);
                if (r.cost < cur.cost - 1e-9) { order = cand; cur = r; better = true; }
              }
            }
          }
        }
      }
      return { order, cost: cur.cost, choice: cur.choice };
    };
    let best = improve(initial);
    if (n > 3) {
      for (let k = 0; k < restarts; k++) {
        // double-bridge style perturbation of the best order so far
        const cut = [0, 0, 0].map(() => 1 + Math.floor(rand() * (n - 1))).sort((a, b) => a - b);
        const o = best.order;
        const next = o.slice(0, cut[0]).concat(o.slice(cut[1], cut[2]), o.slice(cut[0], cut[1]), o.slice(cut[2]));
        const r = improve(next);
        if (r.cost < best.cost - 1e-9) best = r;
      }
    }
    return best;
  }

  // Exact Euclidean TSP by Held-Karp; practical for about 14 points.
  function euclideanOrder(pts) {
    const n = pts.length;
    if (n <= 3) return pts.map((_, i) => i);
    const m = n - 1, size = 1 << m;
    const D = new Float64Array(size * m).fill(Infinity), P = new Int8Array(size * m);
    for (let j = 0; j < m; j++) D[(1 << j) * m + j] = dist(pts[n - 1], pts[j]);
    for (let S = 1; S < size; S++) {
      for (let j = 0; j < m; j++) {
        const v = D[S * m + j];
        if (v === Infinity) continue;
        for (let k = 0; k < m; k++) {
          if (S & (1 << k)) continue;
          const T = S | (1 << k), c = v + dist(pts[j], pts[k]);
          if (c < D[T * m + k]) { D[T * m + k] = c; P[T * m + k] = j; }
        }
      }
    }
    let S = size - 1, j = 0;
    for (let k = 1; k < m; k++) {
      if (D[S * m + k] + dist(pts[k], pts[n - 1]) < D[S * m + j] + dist(pts[j], pts[n - 1])) j = k;
    }
    const order = [];
    while (S) {
      order.push(j);
      const prev = P[S * m + j];
      S &= ~(1 << j);
      j = prev;
    }
    order.push(n - 1);
    order.reverse();
    // fix the direction of travel, which the Euclidean length does not decide
    return order[1] < order[n - 1] ? order : [order[0]].concat(order.slice(1).reverse());
  }

  // Orbit symmetric about the bisector of the angle A-B-C (Algorithm 3),
  // with the sign conventions of the authors' C++ code.
  function symmetricOrbit(A, B, C, theta) {
    const ba = mod(Math.atan2(A.y - B.y, A.x - B.x));
    const bc = mod(Math.atan2(C.y - B.y, C.x - B.x));
    let bis = mod(Math.min(ba, bc) + Math.abs(ba - bc) / 2);
    if (angDist(bis, ba) > angDist(bis + Math.PI, ba)) bis = mod(bis + Math.PI);
    const w = mod(bc - ba) <= Math.PI ? -1 : 1;
    return { xi: mod(bis - w * Math.PI - w * theta / 2), w };
  }

  // ---------- point-target baselines (no orbits) ----------

  function headingNodes(targets, K) {
    return targets.map((t) => Array.from({ length: K }, (_, k) => {
      const q = { x: t.x, y: t.y, th: TWO_PI * k / K };
      return { entry: q, exit: q, time: 0 };
    }));
  }

  // ---------- solve ----------

  // targets: [{x,y}], p: {R, theta, smin, smax, phi, ne, eps, dir}.
  // method: 'max' | 'single' | 'sym' | 'points' | 'alternating'.
  function solve(targets, params, method, seed = 1, restarts = 12) {
    const p = Object.assign({ eps: 0, dir: 0 }, params);
    const lim = limits(p);
    const points = method === 'points' || method === 'alternating';
    if (targets.length < 2) return { ok: false, reason: 'At least two targets are needed.' };
    if (!points && !lim.feasible) {
      return { ok: false, reason: 'No orbit meets the sensing limits: increase the maximum range or pointing error, or reduce the turn radius or current.' };
    }
    const rand = rng(seed);
    let orbits = null, nodes, order, choice;

    if (method === 'sym') {
      orbits = singleOrbits(targets, p);
      order = euclideanOrder(targets);
      const n = order.length;
      nodes = orbits.map(() => []);
      order.forEach((id, k) => {
        const A = targets[order[(k + n - 1) % n]], C = targets[order[(k + 1) % n]];
        const h = symmetricOrbit(A, targets[id], C, p.theta);
        nodes[id] = [orbitNode(orbits[id], h.xi, h.w, p)];
      });
      choice = order.map(() => 0);
    } else if (method === 'alternating') {
      // Savla, Frazzoli, Bullo: every other ETSP edge is flown as a straight line.
      order = euclideanOrder(targets);
      const th = new Array(targets.length).fill(0);
      for (let k = 0; k < order.length; k += 2) {
        const a = targets[order[k]], b = targets[order[(k + 1) % order.length]];
        const h = Math.atan2(b.y - a.y, b.x - a.x);
        th[order[k]] = h;
        // with an odd count the last target keeps the heading toward the first
        if (k + 1 < order.length) th[order[k + 1]] = h;
      }
      nodes = targets.map((t, i) => {
        const q = { x: t.x, y: t.y, th: th[i] };
        return [{ entry: q, exit: q, time: 0 }];
      });
      choice = order.map(() => 0);
    } else {
      if (method === 'points') nodes = headingNodes(targets, 2 * p.ne);
      else {
        orbits = method === 'max' ? maxClusterOrbits(targets, p) : singleOrbits(targets, p);
        nodes = orbitNodes(orbits, p);
      }
      const n = nodes.length;
      const C = costMatrix(nodes, lim.turn, p);
      const sizes = nodes.map((s) => s.length);
      if (n === 1) { // a single orbit needs only the return path
        let best = Infinity, pick = 0;
        nodes[0].forEach((a, i) => {
          const c = a.time + dubinsTime(a.exit, a.entry, lim.turn, p);
          if (c < best) { best = c; pick = i; }
        });
        order = [0];
        choice = [pick];
      } else {
        const centers = orbits || targets;
        // Cheapest edge between each pair of sets gives a lower bound on an order,
        // which skips most candidates without changing the result.
        const low = C.map((row) => row.map((M) => (M ? Math.min(...M.map((r) => Math.min(...r))) : 0)));
        const evaluate = (o, bound) => {
          let lb = 0;
          for (let k = 0; k < n; k++) lb += low[o[k]][o[(k + 1) % n]];
          return lb >= bound ? { cost: Infinity } : bestNodes(o, C, sizes);
        };
        const res = searchOrder(n, evaluate, euclideanOrder(centers), rand, restarts);
        order = res.order;
        choice = res.choice;
      }
    }

    const tour = order.map((id, k) => ({ orbit: orbits ? orbits[id] : null, id, node: nodes[id][choice[k]] }));
    let cost = 0;
    tour.forEach((s, k) => {
      const next = tour[(k + 1) % tour.length];
      cost += s.node.time + dubinsTime(s.node.exit, next.node.entry, lim.turn, p);
    });
    return { ok: true, method, tour, cost, orbits: orbits || [], turn: lim.turn, limits: lim, params: p };
  }

  // Samples {x, y, th (course), t, orbit (step index or -1), w} along the tour.
  function samplePath(sol, step = 0.04) {
    const p = sol.params, out = [];
    let t = 0;
    const push = (q, orbit, w) => {
      const last = out[out.length - 1];
      if (last) {
        const ds = dist(last, q);
        if (ds > 0) t += ds / (p.eps ? groundSpeed(Math.atan2(q.y - last.y, q.x - last.x), p.eps, p.dir) : 1);
      }
      out.push({ x: q.x, y: q.y, th: q.th, t, orbit, w });
    };
    sol.tour.forEach((s, k) => {
      const a = s.node, o = s.orbit;
      if (o) {
        const n = Math.max(2, Math.ceil(o.rho * p.theta / step));
        for (let i = 0; i <= n; i++) {
          const ang = a.xi + a.w * p.theta * i / n;
          push({ x: o.x + o.rho * Math.cos(ang), y: o.y + o.rho * Math.sin(ang), th: ang + a.w * Math.PI / 2 }, k, a.w);
        }
      }
      const next = sol.tour[(k + 1) % sol.tour.length].node;
      const d = DubinsCore.shortestPath(a.exit, next.entry, sol.turn);
      DubinsCore.samplePath(a.exit, d.word, d.tpq, sol.turn, step).forEach((q) => push(q, -1, 0));
    });
    return out;
  }

  return {
    rng, limits, orbitRadius, enclosingCircle, maximalCliques, maxClusterOrbits, singleOrbits,
    orbitNode, orbitNodes, costMatrix, bestNodes, searchOrder, euclideanOrder, symmetricOrbit,
    groundSpeed, heading, dubinsTime, solve, samplePath,
  };
})();
