// Curves of minimax curvature (C. Y. Kaya, L. Noakes, and P. Schrader,
// SIAM J. Control Optim., doi:10.1137/24M1657110, arXiv:2404.12574).

(function (global) {
  'use strict';

  const TAU = 2 * Math.PI;

  function mod2pi(a) {
    return ((a % TAU) + TAU) % TAU;
  }

  function wrapPi(a) {
    return (((a + Math.PI) % TAU) + TAU) % TAU - Math.PI;
  }

  function integrateSegments(start, curvature, segments) {
    let x = start.x, y = start.y, th = start.th;
    const a = curvature;
    for (let i = 0; i < segments.length; i++) {
      const kind = segments[i].kind, xi = segments[i].length;
      if (xi <= 0) continue;
      if (kind === 'S') {
        x += xi * Math.cos(th);
        y += xi * Math.sin(th);
      } else {
        const s = kind === 'L' ? 1 : -1;
        const thNew = th + s * a * xi;
        x += (Math.sin(thNew) - Math.sin(th)) / (s * a);
        y -= (Math.cos(thNew) - Math.cos(th)) / (s * a);
        th = thNew;
      }
    }
    return { x, y, th: mod2pi(th) };
  }

  function sampleCurve(start, curvature, segments, step) {
    const dsTarget = step || 0.02;
    let x = start.x, y = start.y, th = start.th;
    const a = curvature;
    const pts = [{ x, y, th: mod2pi(th) }];
    for (let i = 0; i < segments.length; i++) {
      const kind = segments[i].kind, xi = segments[i].length;
      if (xi <= 1e-12) continue;
      const n = Math.max(1, Math.ceil(xi / dsTarget));
      const ds = xi / n;
      if (kind === 'S') {
        const c = Math.cos(th), sAng = Math.sin(th);
        for (let m = 1; m <= n; m++) {
          pts.push({ x: x + m * ds * c, y: y + m * ds * sAng, th: mod2pi(th) });
        }
        x += xi * c;
        y += xi * sAng;
      } else {
        const s = kind === 'L' ? 1 : -1;
        for (let m = 1; m <= n; m++) {
          const thM = th + s * a * (m * ds);
          pts.push({
            x: x + (Math.sin(thM) - Math.sin(th)) / (s * a),
            y: y - (Math.cos(thM) - Math.cos(th)) / (s * a),
            th: mod2pi(thM),
          });
        }
        const thNew = th + s * a * xi;
        x += (Math.sin(thNew) - Math.sin(th)) / (s * a);
        y -= (Math.cos(thNew) - Math.cos(th)) / (s * a);
        th = thNew;
      }
    }
    return pts;
  }

  function cscAtRadius(start, goal, r, word) {
    const s1 = word[0] === 'L' ? 1 : -1;
    const s2 = word[2] === 'L' ? 1 : -1;
    const c1x = start.x - s1 * r * Math.sin(start.th);
    const c1y = start.y + s1 * r * Math.cos(start.th);
    const c2x = goal.x - s2 * r * Math.sin(goal.th);
    const c2y = goal.y + s2 * r * Math.cos(goal.th);
    const dx = c2x - c1x, dy = c2y - c1y;
    const dist = Math.hypot(dx, dy);
    let ang, p;
    if (s1 === s2) {
      ang = dist > 1e-15 ? Math.atan2(dy, dx) : start.th;
      p = dist;
    } else {
      if (dist < 2.0 * r - 1e-14) return null;
      p = Math.sqrt(Math.max(0.0, dist * dist - 4.0 * r * r));
      ang = Math.atan2(dy, dx) + Math.atan2(2.0 * s1 * r, p);
    }
    let phi1 = mod2pi(s1 * (ang - start.th));
    let phi2 = mod2pi(s2 * (goal.th - ang));
    if (phi1 > TAU - 1e-12) phi1 = 0.0;
    if (phi2 > TAU - 1e-12) phi2 = 0.0;
    return {
      length: r * (phi1 + phi2) + p,
      segments: [
        { kind: word[0], length: r * phi1 },
        { kind: 'S', length: p },
        { kind: word[2], length: r * phi2 },
      ],
    };
  }

  function cccAtRadius(start, goal, r, word, branch) {
    const s1 = word[0] === 'L' ? 1 : -1;
    const s2 = -s1;
    const c1x = start.x - s1 * r * Math.sin(start.th);
    const c1y = start.y + s1 * r * Math.cos(start.th);
    const c3x = goal.x - s1 * r * Math.sin(goal.th);
    const c3y = goal.y + s1 * r * Math.cos(goal.th);
    const dx = c3x - c1x, dy = c3y - c1y;
    const dist = Math.hypot(dx, dy);
    if (dist > 4.0 * r + 1e-14) return null;
    const psi = dist > 1e-15 ? Math.atan2(dy, dx) : 0.0;
    const gamma = Math.acos(Math.max(-1.0, Math.min(1.0, dist / (4.0 * r))));
    const a12 = psi + branch * gamma;
    const c2x = c1x + 2.0 * r * Math.cos(a12);
    const c2y = c1y + 2.0 * r * Math.sin(a12);
    const th1 = a12 + s1 * (0.5 * Math.PI);
    const a23 = Math.atan2(c3y - c2y, c3x - c2x);
    const th2 = a23 - s1 * (0.5 * Math.PI);
    let phi1 = mod2pi(s1 * (th1 - start.th));
    let phi2 = mod2pi(s2 * (th2 - th1));
    let phi3 = mod2pi(s1 * (goal.th - th2));
    if (phi1 > TAU - 1e-12) phi1 = 0.0;
    if (phi2 > TAU - 1e-12) phi2 = 0.0;
    if (phi3 > TAU - 1e-12) phi3 = 0.0;
    return {
      length: r * (phi1 + phi2 + phi3),
      segments: [
        { kind: word[0], length: r * phi1 },
        { kind: word[1], length: r * phi2 },
        { kind: word[2], length: r * phi3 },
      ],
    };
  }

  function bisectRoot(fn, lo, hi) {
    let flo = fn(lo), fhi = fn(hi);
    if (flo === null || fhi === null) return null;
    if (Math.abs(flo) < 1e-13) return lo;
    if (Math.abs(fhi) < 1e-13) return hi;
    if (flo * fhi > 0.0) return null;
    for (let iter = 0; iter < 85; iter++) {
      const mid = 0.5 * (lo + hi);
      const fm = fn(mid);
      if (fm === null) return null;
      if (Math.abs(fm) < 1e-13 || hi - lo < 1e-14 * Math.max(1.0, mid)) return mid;
      if (flo * fm <= 0.0) { hi = mid; fhi = fm; }
      else { lo = mid; flo = fm; }
    }
    return 0.5 * (lo + hi);
  }

  function findEdgeValid(fn, invalidR, validR) {
    let lo = invalidR, hi = validR;
    for (let iter = 0; iter < 50; iter++) {
      const mid = 0.5 * (lo + hi);
      if (fn(mid) === null) lo = mid;
      else hi = mid;
    }
    return hi;
  }

  function compactWord(segments) {
    const kept = [];
    for (let i = 0; i < segments.length; i++) {
      if (segments[i].length > 1e-7) kept.push(segments[i]);
    }
    if (!kept.length) return { word: 'S', segments: kept };
    return { word: kept.map((s) => s.kind).join(''), segments: kept };
  }

  function verifyAndPack(start, goal, tf, curvature, segments, family) {
    const c = compactWord(segments);
    let totalLen = 0;
    for (let i = 0; i < c.segments.length; i++) totalLen += c.segments[i].length;
    if (Math.abs(totalLen - tf) > 1e-6 * Math.max(1.0, tf)) return null;
    const end = integrateSegments(start, curvature, c.segments);
    const posErr = Math.hypot(end.x - goal.x, end.y - goal.y);
    const angErr = Math.abs(wrapPi(end.th - goal.th));
    if (posErr > 1e-5 * Math.max(1.0, tf) || angErr > 1e-5) return null;
    return {
      word: c.word,
      family,
      curvature,
      radius: 1.0 / curvature,
      length: totalLen,
      segments: c.segments,
      endError: Math.max(posErr, angErr),
    };
  }

  function solve(start, goal, tf, nGrid) {
    const gridN = nGrid || 1800;
    const dist = Math.hypot(goal.x - start.x, goal.y - start.y);
    if (tf <= dist + 1e-12) return [];

    const raw = [];

    // 1. Exact collinear loop case (SOS / OS / SO, Proposition 22)
    if (Math.abs(Math.sin(goal.th - start.th)) < 1e-9 && Math.cos(goal.th - start.th) > 1.0 - 1e-9) {
      const proj = (goal.x - start.x) * Math.cos(start.th) + (goal.y - start.y) * Math.sin(start.th);
      const perp = -(goal.x - start.x) * Math.sin(start.th) + (goal.y - start.y) * Math.cos(start.th);
      if (proj >= -1e-9 && Math.abs(perp) < 1e-9 && tf > proj + 1e-12) {
        const r = (tf - proj) / TAU;
        const cand = verifyAndPack(start, goal, tf, 1.0 / r, [
          { kind: 'L', length: TAU * r },
          { kind: 'S', length: proj },
        ], 'SOS');
        if (cand) raw.push(cand);
      }
    }

    // 2. Exact concyclic single-arc or loop case (C / COC / CO / OC, Proposition 24)
    const vx = Math.sin(goal.th) - Math.sin(start.th);
    const vy = -(Math.cos(goal.th) - Math.cos(start.th));
    const v2 = vx * vx + vy * vy;
    if (v2 > 1e-12) {
      const sr = ((goal.x - start.x) * vx + (goal.y - start.y) * vy) / v2;
      const dirs = [{ s: 1, w: 'L', opp: 'R' }, { s: -1, w: 'R', opp: 'L' }];
      for (let dIdx = 0; dIdx < 2; dIdx++) {
        const rC = dirs[dIdx].s * sr;
        if (rC > 1e-9) {
          if (Math.hypot((goal.x - start.x) - sr * vx, (goal.y - start.y) - sr * vy) < 1e-8) {
            let beta = mod2pi(dirs[dIdx].s * (goal.th - start.th));
            if (beta < 1e-12) beta = TAU;
            if (Math.abs(rC * beta - tf) < 1e-6) {
              const cand = verifyAndPack(start, goal, tf, 1.0 / rC, [{ kind: dirs[dIdx].w, length: tf }], 'C');
              if (cand) raw.push(cand);
            } else if (Math.abs(rC * (beta + TAU) - tf) < 1e-6) {
              const cand = verifyAndPack(start, goal, tf, 1.0 / rC, [
                { kind: dirs[dIdx].w, length: rC * beta },
                { kind: dirs[dIdx].opp, length: rC * TAU },
              ], 'COC');
              if (cand) raw.push(cand);
            }
          }
        }
      }
    }

    // 3. Log-spaced scan in turning radius r for CSC and CCC roots
    const rMin = 1e-5 * tf;
    const rMax = 1e4 * tf;
    const ratio = rMax / rMin;
    const rs = new Float64Array(gridN + 1);
    for (let i = 0; i <= gridN; i++) rs[i] = rMin * Math.pow(ratio, i / gridN);

    function checkBracket(fn, evalFn, family, rLo, rHi, fLo, fHi) {
      if (fLo * fHi > 0.0) return;
      const root = bisectRoot(fn, rLo, rHi);
      if (root !== null) {
        const res = evalFn(root);
        if (res !== null) {
          const cand = verifyAndPack(start, goal, tf, 1.0 / root, res.segments, family);
          if (cand) raw.push(cand);
        }
      }
    }

    function handlePair(fn, evalFn, family, rLo, rHi, fLo, fHi) {
      const rMidScale = 0.5 * (rLo + rHi);
      if (Math.abs(fHi - fLo) < 0.5 * TAU * rMidScale) {
        checkBracket(fn, evalFn, family, rLo, rHi, fLo, fHi);
        return;
      }
      let aR = rLo, bR = rHi, fa = fLo, fb = fHi;
      for (let iter = 0; iter < 55; iter++) {
        const mid = 0.5 * (aR + bR);
        const fm = fn(mid);
        if (fm === null) return;
        if (Math.abs(fm - fa) < Math.abs(fm - fb)) { aR = mid; fa = fm; }
        else { bR = mid; fb = fm; }
      }
      if (Math.abs(fa - fLo) < 0.5 * TAU * rMidScale) {
        checkBracket(fn, evalFn, family, rLo, aR, fLo, fa);
      }
      if (Math.abs(fHi - fb) < 0.5 * TAU * rMidScale) {
        checkBracket(fn, evalFn, family, bR, rHi, fb, fHi);
      }
    }

    function scanBranch(evalFn, family) {
      function fn(r) {
        const res = evalFn(r);
        return res === null ? null : res.length - tf;
      }
      let prevR = null, prevF = null;
      for (let i = 0; i <= gridN; i++) {
        const r = rs[i];
        const val = fn(r);
        if (val !== null && prevF !== null) {
          handlePair(fn, evalFn, family, prevR, r, prevF, val);
        } else if (val !== null && prevF === null && prevR !== null) {
          const edgeR = findEdgeValid(fn, prevR, r);
          const fe = fn(edgeR);
          if (fe !== null) handlePair(fn, evalFn, family, edgeR, r, fe, val);
        } else if (val === null && prevF !== null) {
          const edgeR = findEdgeValid(fn, r, prevR);
          const fe = fn(edgeR);
          if (fe !== null) handlePair(fn, evalFn, family, prevR, edgeR, prevF, fe);
        }
        prevR = r;
        prevF = val;
      }
    }

    const cscWords = ['LSL', 'RSR', 'LSR', 'RSL'];
    for (let i = 0; i < cscWords.length; i++) {
      const w = cscWords[i];
      scanBranch((r) => cscAtRadius(start, goal, r, w), 'CSC');
    }

    const cccWords = ['LRL', 'RLR'];
    for (let i = 0; i < cccWords.length; i++) {
      const w = cccWords[i];
      scanBranch((r) => cccAtRadius(start, goal, r, w, 1), 'CCC');
      scanBranch((r) => cccAtRadius(start, goal, r, w, -1), 'CCC');
    }

    raw.sort((a, b) => (a.curvature - b.curvature) || (a.word < b.word ? -1 : (a.word > b.word ? 1 : 0)));
    const uniq = [];
    for (let i = 0; i < raw.length; i++) {
      const cand = raw[i];
      let dup = false;
      for (let j = 0; j < uniq.length; j++) {
        if (uniq[j].word === cand.word && Math.abs(uniq[j].curvature - cand.curvature) < 1e-4 * Math.max(1.0, cand.curvature)) {
          dup = true;
          break;
        }
      }
      if (!dup) uniq.push(cand);
    }
    return uniq;
  }

  function shortestDubins(start, goal, r) {
    let best = null;
    const cscWords = ['LSL', 'RSR', 'LSR', 'RSL'];
    for (let i = 0; i < cscWords.length; i++) {
      const res = cscAtRadius(start, goal, r, cscWords[i]);
      if (res && (!best || res.length < best.length)) {
        const c = compactWord(res.segments);
        best = { word: c.word, length: res.length, curvature: 1.0 / r, radius: r, segments: c.segments };
      }
    }
    const cccWords = ['LRL', 'RLR'];
    for (let i = 0; i < cccWords.length; i++) {
      for (let b = -1; b <= 1; b += 2) {
        const res = cccAtRadius(start, goal, r, cccWords[i], b);
        if (res && (!best || res.length < best.length)) {
          const c = compactWord(res.segments);
          best = { word: c.word, length: res.length, curvature: 1.0 / r, radius: r, segments: c.segments };
        }
      }
    }
    return best;
  }

  global.MinimaxCurvature = {
    TAU,
    mod2pi,
    wrapPi,
    integrateSegments,
    sampleCurve,
    solve,
    shortestDubins,
  };
})(typeof window !== 'undefined' ? window : globalThis);
