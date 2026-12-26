// Dubins orienteering with sampled headings and optional disk sensing
// neighborhoods (DOPN, Penicka et al., Autonomous Robots, 2019): the closed
// tour from a depot that collects the largest score within a length budget.
// No DOM access. Requires dubins-core.js, path-to-circle.js, and dtspn.js.

const Orienteering = (() => {
  const TAU = 2 * Math.PI, H = 8;

  // Exact over the sampled headings (dynamic program over visited subsets).
  function solve(depot, targets, budget, r) {
    const n = targets.length;
    const pose = (i, h) => ({ x: targets[i].x, y: targets[i].y, th: h * TAU / H });
    const node = [];
    for (let i = 0; i < n; i++) for (let h = 0; h < H; h++) node.push(pose(i, h));
    const len = node.map((a) => node.map((b) => DTSPN.leg(a, b, r).length));
    const out = node.map((a) => DTSPN.leg(depot, a, r).length), home = node.map((a) => DTSPN.leg(a, depot, r).length);
    const size = 1 << n, cost = new Float64Array(size * n * H).fill(Infinity), from = new Int32Array(size * n * H).fill(-1);
    for (let i = 0; i < n * H; i++) cost[(1 << (i / H | 0)) * n * H + i] = out[i];
    let best = { score: 0, length: 0, end: -1, mask: 0 };
    for (let mask = 1; mask < size; mask++) {
      let score = 0;
      for (let i = 0; i < n; i++) if (mask >> i & 1) score += targets[i].score;
      for (let a = 0; a < n * H; a++) {
        const c = cost[mask * n * H + a];
        if (c > budget) continue;
        const total = c + home[a];
        if (total <= budget && (score > best.score || (score === best.score && total < best.length))) best = { score, length: total, end: a, mask };
        for (let j = 0; j < n; j++) {
          if (mask >> j & 1) continue;
          for (let h = 0; h < H; h++) {
            const b = j * H + h, key = (mask | 1 << j) * n * H + b, v = c + len[a][b];
            if (v < cost[key]) { cost[key] = v; from[key] = a; }
          }
        }
      }
    }
    const poses = [], order = [];
    for (let a = best.end, mask = best.mask; a >= 0;) {
      poses.unshift(node[a]); order.unshift(a / H | 0);
      const prev = from[mask * n * H + a]; mask ^= 1 << (a / H | 0); a = prev;
    }
    const tour = best.end < 0 ? [] : [depot, ...poses, depot];
    const legs = tour.slice(1).map((b, i) => ({ start: tour[i], ...DTSPN.leg(tour[i], b, r) }));
    return { score: best.score, length: best.length, order, legs };
  }

  const SNAP = 1e-7;
  const angMod = (a) => { const v = ((a % TAU) + TAU) % TAU; return TAU - v < 1e-9 ? 0 : v; };
  const mod2 = (a) => {
    let v = a % TAU;
    if (v < 0) v += TAU;
    return TAU - v < 1e-6 ? 0 : v;
  };

  // Fast scalar shortest Dubins path length matching DTSPN.leg using precomputed
  // cos/sin of the two headings to avoid redundant trig calls in pairwise tables.
  function dubinsLenTrig(ax, ay, ath, cau, sau, bx, by, bth, cav, sav, r) {
    const dx = bx - ax, dy = by - ay;
    const dist = Math.hypot(dx, dy);
    if (dist < 1e-12 && angMod(bth - ath) < SNAP) return 0;
    const D = dist / r;
    let line = 0, cl = 1, sl = 0;
    if (dist > 0) {
      line = Math.atan2(dy, dx);
      cl = dx / dist;
      sl = dy / dist;
    }
    const alpha = mod2(ath - line);
    const beta = mod2(bth - line);
    const ca = cau * cl + sau * sl, sa = sau * cl - cau * sl;
    const cb = cav * cl + sav * sl, sb = sav * cl - cav * sl;
    const cab = cau * cav + sau * sav;
    let best = Infinity, pSq, p, tmp, t, q, L;
    pSq = 2 + D * D - 2 * cab + 2 * D * (sa - sb);
    if (pSq >= -1e-10) {
      p = pSq > 0 ? Math.sqrt(pSq) : 0;
      tmp = Math.atan2(cb - ca, D + sa - sb);
      t = mod2(-alpha + tmp); if (t > TAU - SNAP) t = 0;
      q = mod2(beta - tmp); if (q > TAU - SNAP) q = 0;
      L = t + p + q; if (L < best) best = L;
    }
    pSq = 2 + D * D - 2 * cab + 2 * D * (sb - sa);
    if (pSq >= -1e-10) {
      p = pSq > 0 ? Math.sqrt(pSq) : 0;
      tmp = Math.atan2(ca - cb, D - sa + sb);
      t = mod2(alpha - tmp); if (t > TAU - SNAP) t = 0;
      q = mod2(-beta + tmp); if (q > TAU - SNAP) q = 0;
      L = t + p + q; if (L < best) best = L;
    }
    pSq = -2 + D * D + 2 * cab + 2 * D * (sa + sb);
    if (pSq >= -1e-10) {
      p = pSq > 0 ? Math.sqrt(pSq) : 0;
      tmp = Math.atan2(-ca - cb, D + sa + sb) - Math.atan2(-2, p);
      t = mod2(-alpha + tmp); if (t > TAU - SNAP) t = 0;
      q = mod2(-beta + tmp); if (q > TAU - SNAP) q = 0;
      L = t + p + q; if (L < best) best = L;
    }
    pSq = D * D - 2 + 2 * cab - 2 * D * (sa + sb);
    if (pSq >= -1e-10) {
      p = pSq > 0 ? Math.sqrt(pSq) : 0;
      tmp = Math.atan2(ca + cb, D - sa - sb) - Math.atan2(2, p);
      t = mod2(alpha - tmp); if (t > TAU - SNAP) t = 0;
      q = mod2(beta - tmp); if (q > TAU - SNAP) q = 0;
      L = t + p + q; if (L < best) best = L;
    }
    tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8;
    if (tmp >= -1 && tmp <= 1) {
      p = mod2(TAU - Math.acos(tmp)); if (p > TAU - SNAP) p = 0;
      t = mod2(alpha - Math.atan2(ca - cb, D - sa + sb) + p * 0.5); if (t > TAU - SNAP) t = 0;
      q = mod2(alpha - beta - t + p); if (q > TAU - SNAP) q = 0;
      L = t + p + q; if (L < best) best = L;
    }
    tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8;
    if (tmp >= -1 && tmp <= 1) {
      p = mod2(TAU - Math.acos(tmp)); if (p > TAU - SNAP) p = 0;
      t = mod2(-alpha - Math.atan2(ca - cb, D + sa - sb) + p * 0.5); if (t > TAU - SNAP) t = 0;
      q = mod2(beta - alpha - t + p); if (q > TAU - SNAP) q = 0;
      L = t + p + q; if (L < best) best = L;
    }
    return best * r;
  }

  function dubinsLen(ax, ay, ath, bx, by, bth, r) {
    return dubinsLenTrig(ax, ay, ath, Math.cos(ath), Math.sin(ath), bx, by, bth, Math.cos(bth), Math.sin(bth), r);
  }

  // Clamp point (x, y) to the closed sensing disk of radius rho around c.
  function clampDisk(x, y, c, rho) {
    const dx = x - c.x, dy = y - c.y, d = Math.hypot(dx, dy);
    const rSafe = rho * (1 - 1e-12);
    if (d <= rSafe) return { x, y };
    const sc = rSafe / d;
    return { x: c.x + dx * sc, y: c.y + dy * sc };
  }

  // Continuous Local Iterative Optimization (LIO) over waypoint positions
  // inside each sensing disk and headings, for a fixed visiting sequence
  // (Penicka et al., 2019, Section 4.3).
  function refineSequence(depot, targets, order, initPoses, r, rho, maxPass = 8) {
    const m = order.length;
    if (m === 0) return { poses: [], length: 0 };
    const poses = initPoses.map((q, k) => {
      const pt = clampDisk(q.x, q.y, targets[order[k]], rho);
      return { x: pt.x, y: pt.y, th: angMod(q.th) };
    });
    const segCost = (a, b) => dubinsLen(a.x, a.y, a.th, b.x, b.y, b.th, r);
    const totalCost = () => {
      let s = segCost(depot, poses[0]);
      for (let i = 0; i < m - 1; i++) s += segCost(poses[i], poses[i + 1]);
      return s + segCost(poses[m - 1], depot);
    };
    let prevTotal = totalCost();
    const rSafe = rho * (1 - 1e-12);
    for (let pass = 0; pass < maxPass; pass++) {
      let stepPos = rho * Math.pow(0.45, pass);
      let stepAng = (Math.PI / 4) * Math.pow(0.45, pass);
      for (let k = 0; k < m; k++) {
        const prev = k === 0 ? depot : poses[k - 1];
        const next = k === m - 1 ? depot : poses[k + 1];
        const c = targets[order[k]];
        let q = poses[k];
        let bestC = segCost(prev, q) + segCost(q, next);
        let sPos = stepPos, sAng = stepAng;
        for (let it = 0; it < 6; it++) {
          // Optimize heading
          for (const sgn of [1, -1]) {
            const th = angMod(q.th + sgn * sAng);
            const cand = { x: q.x, y: q.y, th };
            const cost = segCost(prev, cand) + segCost(cand, next);
            if (cost < bestC - 1e-9) { q = cand; bestC = cost; }
          }
          // Optimize angular position on circle at current radius, boundary, and interior half-radius
          const rx = q.x - c.x, ry = q.y - c.y;
          const rad = Math.hypot(rx, ry);
          const phi0 = rad > 1e-9 ? Math.atan2(ry, rx) : Math.atan2(prev.y - c.y, prev.x - c.x);
          const rads = rad > 1e-6 && rad < rSafe * 0.99 ? [rad, rSafe, 0.5 * rad] : [rSafe, 0.5 * rSafe];
          for (const rr of rads) {
            for (const sgn of [1, -1]) {
              const phi = phi0 + sgn * sAng;
              const cand = { x: c.x + rr * Math.cos(phi), y: c.y + rr * Math.sin(phi), th: q.th };
              const cost = segCost(prev, cand) + segCost(cand, next);
              if (cost < bestC - 1e-9) { q = cand; bestC = cost; }
            }
          }
          // Check radial contraction toward target center
          if (rad > 1e-6) {
            for (const rr of [0, 0.5 * rad]) {
              const cand = { x: c.x + rr * Math.cos(phi0), y: c.y + rr * Math.sin(phi0), th: q.th };
              const cost = segCost(prev, cand) + segCost(cand, next);
              if (cost < bestC - 1e-9) { q = cand; bestC = cost; }
            }
          }
          // Optimize projected Cartesian step inside disk
          for (const [dx, dy] of [[sPos, 0], [-sPos, 0], [0, sPos], [0, -sPos]]) {
            const pt = clampDisk(q.x + dx, q.y + dy, c, rho);
            const cand = { x: pt.x, y: pt.y, th: q.th };
            const cost = segCost(prev, cand) + segCost(cand, next);
            if (cost < bestC - 1e-9) { q = cand; bestC = cost; }
          }
          sPos *= 0.5;
          sAng *= 0.5;
        }
        poses[k] = q;
      }
      const curTotal = totalCost();
      if (prevTotal - curTotal < 1e-5) break;
      prevTotal = curTotal;
    }
    return { poses, length: prevTotal };
  }

  function buildLegs(depot, poses, r) {
    if (!poses.length) return { legs: [], length: 0 };
    const tour = [depot, ...poses, depot];
    const legs = [];
    let total = 0;
    for (let i = 0; i < tour.length - 1; i++) {
      const a = tour[i], b = tour[i + 1];
      const leg = (Math.hypot(b.x - a.x, b.y - a.y) < 1e-12 && angMod(b.th - a.th) < SNAP)
        ? { word: 'LSL', tpq: [0, 0, 0], length: 0 }
        : DTSPN.leg(a, b, r);
      legs.push({ start: a, ...leg });
      total += leg.length;
    }
    return { legs, length: total };
  }

  // Dubins Orienteering Problem with Neighborhoods (Penicka et al., 2019):
  // exact subset DP on sampled disk configurations followed by continuous
  // local iterative optimization (LIO) of waypoint positions and headings.
  function solveNeighborhoods(depot, targets, budget, r, rho) {
    if (!(rho > 0)) return solve(depot, targets, budget, r);
    const n = targets.length;
    if (n === 0) return { score: 0, length: 0, order: [], poses: [], legs: [] };

    // Sample center (ensuring rho=0 tours are included) + O boundary points,
    // each with H headings, plus depot pose when depot lies inside a disk.
    const O = 8;
    const rSafe = rho * (1 - 1e-12);
    const sets = [];
    const offsets = new Int32Array(n + 1);
    const node = [];
    for (let i = 0; i < n; i++) {
      offsets[i] = node.length;
      const c = targets[i];
      const pts = [{ x: c.x, y: c.y }];
      for (let k = 0; k < O; k++) {
        const a = (k * TAU) / O;
        pts.push({ x: c.x + rSafe * Math.cos(a), y: c.y + rSafe * Math.sin(a) });
      }
      const list = [];
      for (let p = 0; p < pts.length; p++) {
        for (let h = 0; h < H; h++) {
          const q = { x: pts[p].x, y: pts[p].y, th: (h * TAU) / H };
          list.push(q);
          node.push(q);
        }
      }
      if (Math.hypot(depot.x - c.x, depot.y - c.y) <= rho + 1e-12) {
        const q = { x: depot.x, y: depot.y, th: angMod(depot.th) };
        list.push(q);
        node.push(q);
      }
      sets.push(list);
    }
    offsets[n] = node.length;
    const totalNodes = node.length;

    // Fallback heuristic for large target counts (n > 8).
    if (n > 8) {
      const bestSample = (prev, idx, next) => {
        let pick = sets[idx][0], bestC = Infinity;
        for (const q of sets[idx]) {
          const c = dubinsLen(prev.x, prev.y, prev.th, q.x, q.y, q.th, r)
            + dubinsLen(q.x, q.y, q.th, next.x, next.y, next.th, r);
          if (c < bestC) { bestC = c; pick = q; }
        }
        return pick;
      };
      let order = [], poses = [], score = 0, len = 0;
      const used = new Uint8Array(n);
      while (true) {
        let bestGain = -1, bestCand = null;
        for (let i = 0; i < n; i++) {
          if (used[i]) continue;
          for (let pos = 0; pos <= order.length; pos++) {
            const prev = pos === 0 ? depot : poses[pos - 1];
            const next = pos === order.length ? depot : poses[pos];
            const q = bestSample(prev, i, next);
            const candOrder = order.slice(0, pos).concat([i], order.slice(pos));
            const candPoses = poses.slice(0, pos).concat([q], poses.slice(pos));
            const ref = refineSequence(depot, targets, candOrder, candPoses, r, rho, 5);
            if (ref.length <= budget + 1e-9) {
              const delta = Math.max(1e-6, ref.length - len);
              const gain = targets[i].score / delta;
              if (gain > bestGain) {
                bestGain = gain;
                bestCand = { i, order: candOrder, poses: ref.poses, length: ref.length };
              }
            }
          }
        }
        if (!bestCand) break;
        used[bestCand.i] = 1;
        order = bestCand.order;
        poses = bestCand.poses;
        len = bestCand.length;
        score += targets[bestCand.i].score;
      }
      const built = buildLegs(depot, poses, r);
      return { score, length: built.length, order, poses, legs: built.legs };
    }

    // Precompute pairwise Dubins distances (skipping same-target pairs and reusing heading trig).
    const targetOf = new Int32Array(totalNodes);
    const nodeCos = new Float64Array(totalNodes);
    const nodeSin = new Float64Array(totalNodes);
    for (let i = 0; i < n; i++) {
      for (let u = offsets[i]; u < offsets[i + 1]; u++) {
        targetOf[u] = i;
        nodeCos[u] = Math.cos(node[u].th);
        nodeSin[u] = Math.sin(node[u].th);
      }
    }
    const dCos = Math.cos(depot.th), dSin = Math.sin(depot.th);
    const out = new Float64Array(totalNodes);
    const home = new Float64Array(totalNodes);
    const lenMat = new Float64Array(totalNodes * totalNodes);
    for (let u = 0; u < totalNodes; u++) {
      const a = node[u], cau = nodeCos[u], sau = nodeSin[u], ti = targetOf[u];
      out[u] = dubinsLenTrig(depot.x, depot.y, depot.th, dCos, dSin, a.x, a.y, a.th, cau, sau, r);
      home[u] = dubinsLenTrig(a.x, a.y, a.th, cau, sau, depot.x, depot.y, depot.th, dCos, dSin, r);
      const row = u * totalNodes;
      for (let v = 0; v < totalNodes; v++) {
        if (targetOf[v] === ti) continue;
        const b = node[v];
        lenMat[row + v] = dubinsLenTrig(a.x, a.y, a.th, cau, sau, b.x, b.y, b.th, nodeCos[v], nodeSin[v], r);
      }
    }

    // Stage 1: Exact subset DP over all sampled configurations.
    const size = 1 << n;
    const relax = budget * 1.45;
    const cost = new Float64Array(size * totalNodes).fill(Infinity);
    const from = new Int32Array(size * totalNodes).fill(-1);
    for (let i = 0; i < n; i++) {
      for (let u = offsets[i]; u < offsets[i + 1]; u++) {
        cost[(1 << i) * totalNodes + u] = out[u];
      }
    }

    const maskScore = new Float64Array(size);
    const maskBestLen = new Float64Array(size).fill(Infinity);
    const maskBestEnd = new Int32Array(size).fill(-1);
    for (let mask = 1; mask < size; mask++) {
      let sc = 0;
      for (let i = 0; i < n; i++) if ((mask >> i) & 1) sc += targets[i].score;
      maskScore[mask] = sc;
      const base = mask * totalNodes;
      for (let i = 0; i < n; i++) {
        if (!((mask >> i) & 1)) continue;
        for (let u = offsets[i]; u < offsets[i + 1]; u++) {
          const c = cost[base + u];
          if (c > relax) continue;
          const tot = c + home[u];
          if (tot < maskBestLen[mask]) {
            maskBestLen[mask] = tot;
            maskBestEnd[mask] = u;
          }
          const row = u * totalNodes;
          for (let j = 0; j < n; j++) {
            if ((mask >> j) & 1) continue;
            const nBase = (mask | (1 << j)) * totalNodes;
            for (let v = offsets[j]; v < offsets[j + 1]; v++) {
              const nv = c + lenMat[row + v];
              if (nv < cost[nBase + v]) {
                cost[nBase + v] = nv;
                from[nBase + v] = u;
              }
            }
          }
        }
      }
    }

    // Fast center-only subset DP (n*H nodes) so large-rho boundary samples never
    // trap a subset in a worse visiting order than a smaller-radius interior tour.
    const cN = n * H;
    const cCost = new Float64Array(size * cN).fill(Infinity);
    const cFrom = new Int32Array(size * cN).fill(-1);
    const cBestLen = new Float64Array(size).fill(Infinity);
    const cBestEnd = new Int32Array(size).fill(-1);
    for (let i = 0; i < n; i++) {
      for (let h = 0; h < H; h++) {
        const u = offsets[i] + h;
        cCost[(1 << i) * cN + i * H + h] = out[u];
      }
    }
    for (let mask = 1; mask < size; mask++) {
      const base = mask * cN;
      for (let i = 0; i < n; i++) {
        if (!((mask >> i) & 1)) continue;
        for (let h = 0; h < H; h++) {
          const a = i * H + h, c = cCost[base + a];
          if (c === Infinity) continue;
          const u = offsets[i] + h;
          const tot = c + home[u];
          if (tot < cBestLen[mask]) { cBestLen[mask] = tot; cBestEnd[mask] = a; }
          const row = u * totalNodes;
          for (let j = 0; j < n; j++) {
            if ((mask >> j) & 1) continue;
            const nBase = (mask | (1 << j)) * cN;
            const jOff = offsets[j];
            for (let hb = 0; hb < H; hb++) {
              const b = j * H + hb;
              const nv = c + lenMat[row + jOff + hb];
              if (nv < cCost[nBase + b]) { cCost[nBase + b] = nv; cFrom[nBase + b] = a; }
            }
          }
        }
      }
    }

    function extractMask(mask) {
      const poses = [], order = [];
      for (let u = maskBestEnd[mask], m = mask; u >= 0;) {
        const ti = targetOf[u];
        poses.unshift(node[u]);
        order.unshift(ti);
        const prev = from[m * totalNodes + u];
        m ^= 1 << ti;
        u = prev;
      }
      return { order, poses };
    }

    function extractCenterMask(mask) {
      const poses = [], order = [];
      for (let a = cBestEnd[mask], m = mask; a >= 0;) {
        const ti = (a / H) | 0, h = a - ti * H;
        poses.unshift(node[offsets[ti] + h]);
        order.unshift(ti);
        const prev = cFrom[m * cN + a];
        m ^= 1 << ti;
        a = prev;
      }
      return { order, poses };
    }

    // Stage 2: Continuous LIO on top candidate subsets.
    let best = { score: 0, length: 0, order: [], poses: [] };
    const cands = [];
    for (let mask = 1; mask < size; mask++) {
      if ((maskBestEnd[mask] >= 0 && maskBestLen[mask] <= relax) || (cBestEnd[mask] >= 0 && cBestLen[mask] <= relax * 1.4)) {
        cands.push(mask);
      }
    }
    cands.sort((a, b) => (maskScore[b] - maskScore[a]) || (Math.min(maskBestLen[a], cBestLen[a]) - Math.min(maskBestLen[b], cBestLen[b])));

    const consider = (sc, ord, pos, passes = 8) => {
      const ref = refineSequence(depot, targets, ord, pos, r, rho, passes);
      if (ref.length <= budget + 1e-9) {
        if (sc > best.score || (sc === best.score && ref.length < best.length - 1e-9)) {
          const full = passes < 8 ? refineSequence(depot, targets, ord, ref.poses, r, rho, 8) : ref;
          if (full.length <= budget + 1e-9 && (sc > best.score || (sc === best.score && full.length < best.length - 1e-9))) {
            best = { score: sc, length: full.length, order: ord.slice(), poses: full.poses };
          }
          return full;
        }
      }
      return ref;
    };

    const tryOrderNeighbors = (sc, seedOrd, seedPos, stopOnBeat, withReloc, passes) => {
      const m = seedOrd.length;
      if (m < 2) return;
      for (let a = 0; a < m && (!stopOnBeat || sc > best.score); a++) {
        for (let b = a + 1; b < m && (!stopOnBeat || sc > best.score); b++) {
          const ord = seedOrd.slice(), pos = seedPos.slice();
          const tO = ord[a]; ord[a] = ord[b]; ord[b] = tO;
          const tP = pos[a]; pos[a] = pos[b]; pos[b] = tP;
          consider(sc, ord, pos, passes);
        }
      }
      if (!withReloc) return;
      for (let a = 0; a < m && (!stopOnBeat || sc > best.score); a++) {
        for (let b = 0; b < m && (!stopOnBeat || sc > best.score); b++) {
          if (b === a || b === a - 1) continue;
          const ord = seedOrd.slice(), pos = seedPos.slice();
          const [oA] = ord.splice(a, 1);
          const [pA] = pos.splice(a, 1);
          ord.splice(b > a ? b - 1 : b, 0, oA);
          pos.splice(b > a ? b - 1 : b, 0, pA);
          consider(sc, ord, pos, passes);
        }
      }
    };

    let refinedEqual = 0, rescues = 0;
    for (let ci = 0; ci < cands.length; ci++) {
      const mask = cands[ci];
      const sc = maskScore[mask];
      if (sc < best.score) break;
      if (sc === best.score && refinedEqual >= 6 && maskBestLen[mask] > best.length * 1.15) continue;
      if (sc === best.score) refinedEqual++;
      let ref = null, refOrd = null;
      if (maskBestEnd[mask] >= 0) {
        const ext = extractMask(mask);
        ref = consider(sc, ext.order, ext.poses, 8);
        refOrd = ext.order;
      }
      if (cBestEnd[mask] >= 0) {
        const cExt = extractCenterMask(mask);
        const sameOrd = refOrd && cExt.order.length === refOrd.length && cExt.order.every((v, k) => v === refOrd[k]);
        if (!sameOrd || sc > best.score) {
          const cRef = consider(sc, cExt.order, cExt.poses, 6);
          if (!ref || cRef.length < ref.length) { ref = cRef; refOrd = cExt.order; }
        }
      }
      if (ref && refOrd && refOrd.length > 1) {
        if (sc > best.score && rescues < 2 && ref.length > budget + 1e-9 && ref.length <= budget * 1.15) {
          rescues++;
          tryOrderNeighbors(sc, refOrd, ref.poses, true, true, 5);
        }
      }
    }

    // Stage 3: Claim any unvisited target whose sensing disk is crossed by the tour at zero extra length.
    let built = buildLegs(depot, best.poses, r);
    const visited = new Uint8Array(n);
    for (const ti of best.order) visited[ti] = 1;
    let addedFree = true;
    while (addedFree && built.legs.length) {
      addedFree = false;
      for (let legIdx = 0; legIdx < built.legs.length && !addedFree; legIdx++) {
        const leg = built.legs[legIdx];
        if (leg.length <= 1e-9) continue;
        const pts = DubinsCore.samplePath(leg.start, leg.word, leg.tpq, r, 0.05);
        for (let ti = 0; ti < n && !addedFree; ti++) {
          if (visited[ti]) continue;
          const c = targets[ti];
          let bestPt = null, bestD = rho * (1 - 1e-6);
          for (let pi = 0; pi < pts.length; pi++) {
            const d = Math.hypot(pts[pi].x - c.x, pts[pi].y - c.y);
            if (d <= bestD) { bestD = d; bestPt = pts[pi]; }
          }
          if (bestPt) {
            const candOrder = best.order.slice(0, legIdx).concat([ti], best.order.slice(legIdx));
            const candPoses = best.poses.slice(0, legIdx).concat([{ x: bestPt.x, y: bestPt.y, th: angMod(bestPt.th) }], best.poses.slice(legIdx));
            const candBuilt = buildLegs(depot, candPoses, r);
            if (candBuilt.length <= budget + 1e-7) {
              visited[ti] = 1;
              best = { score: best.score + targets[ti].score, length: candBuilt.length, order: candOrder, poses: candPoses };
              const refFree = refineSequence(depot, targets, best.order, best.poses, r, rho, 4);
              if (refFree.length <= best.length + 1e-9) {
                best.poses = refFree.poses;
                best.length = refFree.length;
              }
              built = buildLegs(depot, best.poses, r);
              addedFree = true;
            }
          }
        }
      }
    }
    if (built.length > budget + 1e-7) {
      // Safety fallback if rounding pushed slightly past budget: fall back to exact baseline.
      const base = solve(depot, targets, budget, r);
      return { ...base, poses: base.order.map((i, k) => base.legs[k + 1] ? base.legs[k + 1].start : { x: targets[i].x, y: targets[i].y, th: 0 }) };
    }
    return { score: best.score, length: built.length, order: best.order, poses: best.poses, legs: built.legs };
  }

  return { solve, solveNeighborhoods };
})();
