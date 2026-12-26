// CAUTION: please cite the original authors. Written by an AI agent for dubinspaths.com.
// Method: P. Robuffo Giordano and M. Vendittelli, "Shortest paths to obstacles for a
// polygonal Dubins car," IEEE Transactions on Robotics, 2009, doi:10.1109/TRO.2008.2011421.
// (CCC paths are also checked).
(function (root) {
  const PI = Math.PI, TAU = 2 * Math.PI, EPS = 1e-9;
  const TURN = { L: 1, R: -1, S: 0 };
  const { cos, sin, atan2, acos, hypot, sqrt, abs, max, min } = Math;

  const mod2pi = (a) => { const m = ((a % TAU) + TAU) % TAU; return m > TAU - 1e-8 ? 0 : m; };
  const clip = (x) => max(-1, min(1, x));
  const near = (x) => abs(x) <= 1 + 1e-10;
  const letter = (s) => (s > 0 ? 'L' : 'R');

  // Solutions x of A sin x + B cos x + C = 0.
  function trig(A, B, C) {
    const mag = hypot(A, B);
    if (mag < EPS || abs(C) > mag * (1 + 1e-10)) return [];
    const mid = atan2(A, B), half = acos(clip(-C / mag));
    return [mid + half, mid - half];
  }
  function quad(a, b, c) {
    const disc = b * b - 4 * a * c;
    if (disc < -1e-10) return [];
    const r = sqrt(max(disc, 0));
    return [(-b + r) / (2 * a), (-b - r) / (2 * a)];
  }

  function edges(poly) {
    const n = poly.length;
    if (n < 2) return [];
    return poly.slice(0, n > 2 ? n : 1).map((p, i) => [p, poly[(i + 1) % n]]);
  }
  function inside(p, poly) {
    if (poly.length < 3) return false;
    let hit = false;
    for (const [[ax, ay], [bx, by]] of edges(poly)) {
      if ((ay > p[1]) !== (by > p[1]) && p[0] < ax + (p[1] - ay) * (bx - ax) / (by - ay)) hit = !hit;
    }
    return hit;
  }
  const side = (p, q, r) => (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
  const cross = (a, b, c, d) => side(a, b, c) * side(a, b, d) < 0 && side(c, d, a) * side(c, d, b) < 0;
  const overlap = (p, q) => p.some((v) => inside(v, q)) || q.some((v) => inside(v, p)) ||
    edges(p).some(([a, b]) => edges(q).some(([c, d]) => cross(a, b, c, d)));

  // Pose [x, y, heading] after following segments [[letter, length], ...].
  function endPose(segments, pose = [0, 0, 0], rho = 1) {
    let [x, y, th] = pose;
    for (const [c, len] of segments) {
      const s = TURN[c];
      if (s === 0) { x += len * cos(th); y += len * sin(th); continue; }
      const next = th + s * len / rho;
      x += s * rho * (sin(next) - sin(th));
      y -= s * rho * (cos(next) - cos(th));
      th = next;
    }
    return [x, y, th];
  }
  function bodyToWorld(v, [x, y, th]) {
    const c = cos(th), s = sin(th);
    return [x + c * v[0] - s * v[1], y + s * v[0] + c * v[1]];
  }

  // Candidate paths for unit radius from the origin with heading 0.
  const p1 = (s1, a) => [sin(a), s1 * (1 - cos(a))];
  const firstArcToPoint = (s1, o) => trig(-s1 * o[0], o[1] - s1, s1).map(mod2pi);
  const lastArcForCorner = (s2, v) => trig(v[0], s2 * v[1] - 1, 1).map(mod2pi);
  const csc = (s1, s2, a, b, e) => [letter(s1) + 'S' + letter(s2), [a, b, e]];
  const cc = (s, a, b) => [letter(s) + letter(-s), [a, b]];
  const alongArc = (s2, e, u, w) => sin(e) + u * cos(e) - s2 * w * sin(e);
  const SIGNS = [1, -1], PAIRS = [[1, 1], [1, -1], [-1, 1], [-1, -1]];

  function vv(v, o, out) {
    for (const [s1, s2] of PAIRS) for (const e of lastArcForCorner(s2, v)) for (const a of firstArcToPoint(s1, o)) {
      const p = p1(s1, a), h = s1 * a;
      out(csc(s1, s2, a, cos(h) * (o[0] - p[0]) + sin(h) * (o[1] - p[1]) - alongArc(s2, e, v[0], v[1]), e));
    }
    for (const s of SIGNS) {
      const rx = v[0], ry = v[1] + s, d = hypot(rx, ry), zx = o[0], zy = o[1] - s, D = hypot(zx, zy);
      if (D > EPS) {
        const c = (D * D + 4 - d * d) / (4 * D);
        if (near(c)) for (const sign of SIGNS) {
          const g = atan2(zy, zx) + sign * acos(clip(c)), a = mod2pi(atan2(cos(g), -s * sin(g)));
          const th = atan2(o[1] - (s + 2 * sin(g)), o[0] - 2 * cos(g)) - atan2(ry, rx);
          out(cc(s, a, mod2pi(a - s * th)));
        }
      }
      if (D > EPS && abs(hypot(v[0], v[1] - s) - D) < 1e-9) {
        out([letter(s), [mod2pi(s * (atan2(zy, zx) - atan2(v[1] - s, v[0])))]]);
      }
    }
  }

  function sideFrame(o1, o2) {
    const alpha = atan2(o2[1] - o1[1], o2[0] - o1[0]) + PI / 2;
    const n = [cos(alpha), sin(alpha)];
    return { alpha, n, t: [-n[1], n[0]], c: n[0] * o1[0] + n[1] * o1[1] };
  }

  function ve(v, o1, o2, out) {
    const { alpha, n, t, c } = sideFrame(o1, o2);
    for (const [s1, s2] of PAIRS) for (const e of lastArcForCorner(s2, v)) for (const h of [alpha, alpha + PI]) {
      const a = mod2pi(s1 * h), p = p1(s1, a), dot = cos(h) * n[0] + sin(h) * n[1];
      out(csc(s1, s2, a, (c - n[0] * p[0] - n[1] * p[1]) / dot - alongArc(s2, e, v[0], v[1]), e));
    }
    for (const s of SIGNS) {
      const K = c - n[1] * s, rx = v[0], ry = v[1] + s;
      for (const x of quad(3, -4 * K, K * K + 1 - (rx * rx + ry * ry))) {
        if (!near(x)) continue;
        for (const sign of SIGNS) {
          const g = alpha + sign * acos(clip(x)), a = mod2pi(atan2(cos(g), -s * sin(g)));
          const tp = t[0] * cos(g) + t[1] * (s + sin(g));
          const qx = c * n[0] + tp * t[0], qy = c * n[1] + tp * t[1];
          const th = atan2(qy - (s + 2 * sin(g)), qx - 2 * cos(g)) - atan2(ry, rx);
          out(cc(s, a, mod2pi(a - s * th)));
        }
      }
      const d = hypot(v[0], v[1] - s);
      if (d > EPS) {
        const x = (c - n[1] * s) / d;
        if (near(x)) for (const sign of SIGNS) {
          const th = alpha - atan2(v[1] - s, v[0]) + sign * acos(clip(x));
          out([letter(s), [mod2pi(s * th)]]);
        }
      }
    }
  }

  function ev(v1, v2, o, out) {
    const beta = atan2(v2[1] - v1[1], v2[0] - v1[0]) + PI / 2;
    const m = [cos(beta), sin(beta)], k = m[0] * v1[0] + m[1] * v1[1];
    for (const [s1, s2] of PAIRS) for (const j of [0, 1]) {
      const e = mod2pi(-s2 * (beta + j * PI)), ce = cos(e), se = sin(e);
      const f1 = s2 * (1 - ce) + s2 * se * v1[0] + ce * v1[1];
      const f2 = s2 * (1 - ce) + s2 * se * v2[0] + ce * v2[1];
      if (abs(f2 - f1) < EPS) continue;
      const lam = -f1 / (f2 - f1);
      const u = v1[0] + lam * (v2[0] - v1[0]), w = v1[1] + lam * (v2[1] - v1[1]);
      for (const a of firstArcToPoint(s1, o)) {
        const p = p1(s1, a), h = s1 * a;
        out(csc(s1, s2, a, cos(h) * (o[0] - p[0]) + sin(h) * (o[1] - p[1]) - alongArc(s2, e, u, w), e));
      }
    }
    for (const s of SIGNS) {
      const zx = o[0], zy = o[1] - s, D = hypot(zx, zy), K = k + s * m[1];
      if (D <= EPS) continue;
      for (const lam of quad(3, -2 * K, 1 - D * D)) {
        const c = (D * D + 1 - lam * lam) / (2 * D);
        if (abs(lam) < EPS || !near(c)) continue;
        for (const sign of SIGNS) {
          const g = atan2(zy, zx) + sign * acos(clip(c)), a = mod2pi(atan2(cos(g), -s * sin(g)));
          const th = atan2((zy - sin(g)) / lam, (zx - cos(g)) / lam) - beta;
          out(cc(s, a, mod2pi(a - s * th)));
        }
      }
      const x = (k - s * m[1]) / D;
      if (near(x)) for (const sign of SIGNS) {
        const th = atan2(zy, zx) - beta + sign * acos(clip(x));
        out([letter(s), [mod2pi(s * th)]]);
      }
    }
  }

  // CCC path from the directions g1, g2 between consecutive turn centers.
  function cccPath(s, g1, g2, th) {
    const a = mod2pi(atan2(cos(g1), -s * sin(g1))), h2 = atan2(-s * cos(g2), s * sin(g2));
    return [letter(s) + letter(-s) + letter(s), [a, mod2pi(a - s * h2), mod2pi(s * (th - h2))]];
  }

  function cccVv(v, o, out) {
    for (const s of SIGNS) {
      const rx = v[0], ry = v[1] - s, d = hypot(rx, ry), zx = o[0], zy = o[1] - s, D = hypot(zx, zy);
      const delta = (D * D - d * d) / 8;
      for (const x2 of quad(3, 4 * delta + 1 - D * D, delta * delta)) {
        if (!(x2 > EPS && x2 <= 1 + 1e-10)) continue;
        for (const x of [sqrt(x2), -sqrt(x2)]) for (const sign of SIGNS) {
          const lam = x + delta / x, half = sign * acos(clip(x));
          const mid = atan2(zy, zx) - atan2(sin(half), cos(half) + lam), g1 = mid + half, g2 = mid - half;
          const cx = 2 * (cos(g1) + cos(g2)), cy = s + 2 * (sin(g1) + sin(g2));
          out(cccPath(s, g1, g2, atan2(o[1] - cy, o[0] - cx) - atan2(ry, rx)));
        }
      }
    }
  }

  function cccVe(v, o1, o2, out) {
    const { alpha, n, t, c } = sideFrame(o1, o2);
    for (const s of SIGNS) {
      const rx = v[0], ry = v[1] - s, K = c - n[1] * s;
      for (const x of quad(15, -8 * K, K * K + 1 - (rx * rx + ry * ry))) {
        if (!near(x)) continue;
        for (const sign of SIGNS) {
          const half = sign * acos(clip(x)), g1 = alpha + half, g2 = alpha - half;
          const cx = 2 * (cos(g1) + cos(g2)), cy = s + 2 * (sin(g1) + sin(g2));
          const tp = t[0] * cos(g1) + t[1] * (s + sin(g1));
          const qx = c * n[0] + tp * t[0], qy = c * n[1] + tp * t[1];
          out(cccPath(s, g1, g2, atan2(qy - cy, qx - cx) - atan2(ry, rx)));
        }
      }
    }
  }

  function cccEv(v1, v2, o, out) {
    const beta = atan2(v2[1] - v1[1], v2[0] - v1[0]) + PI / 2;
    const m = [cos(beta), sin(beta)], k = m[0] * v1[0] + m[1] * v1[1];
    for (const s of SIGNS) {
      const zx = o[0], zy = o[1] - s, D = hypot(zx, zy), K = k - s * m[1];
      for (const x of quad(15, 8 * K, K * K + 1 - D * D)) {
        if (!near(x)) continue;
        for (const sign of SIGNS) {
          const half = sign * acos(clip(x));
          const mid = atan2(zy, zx) - atan2(sin(half), cos(half) + K + 3 * x);
          out(cccPath(s, mid + half, mid - half, mid - beta));
        }
      }
    }
  }

  function segDistance(p, a, b) {
    const dx = b[0] - a[0], dy = b[1] - a[1], L2 = dx * dx + dy * dy;
    const lam = L2 < EPS ? 0 : max(0, min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2));
    return hypot(p[0] - a[0] - lam * dx, p[1] - a[1] - lam * dy);
  }

  // Returns { paper, all }: the shortest candidate among the families of the
  // paper, and the shortest when CCC paths are also checked. Each is
  // { length, word, segments, kind, obstacle, point }, or null.
  function shortest(robot, obstacles, rho = 1, start = [0, 0, 0]) {
    const [x0, y0, th0] = start, c0 = cos(th0), s0 = sin(th0);
    const local = ([px, py]) => {
      const dx = px - x0, dy = py - y0;
      return [(c0 * dx + s0 * dy) / rho, (-s0 * dx + c0 * dy) / rho];
    };
    const body = robot.map(([u, w]) => [u / rho, w / rho]);
    const polys = obstacles.map((poly) => poly.map(local));
    for (let j = 0; j < polys.length; j++) {
      if (overlap(body, polys[j])) {
        const zero = { length: 0, word: '-', segments: [], kind: 'overlap', obstacle: j, point: null };
        return { paper: zero, all: zero };
      }
    }
    let best = null;
    const consider = (kind, j, target) => ([word, raw]) => {
      if (raw.some((t) => !(t >= -1e-9))) return;
      const params = raw.map((t) => max(t, 0));
      const length = params.reduce((a, b) => a + b, 0);
      if (best && length >= best.length - 1e-12) return;
      const pose = endPose(params.map((t, i) => [word[i], t]));
      let gap, point;
      if (kind === 'VV') {
        const q = bodyToWorld(target[0], pose);
        gap = hypot(q[0] - target[1][0], q[1] - target[1][1]); point = target[1];
      } else if (kind === 'VE') {
        point = bodyToWorld(target[0], pose);
        gap = segDistance(point, ...target[1]);
      } else {
        point = target[1];
        gap = segDistance(point, ...target[0].map((v) => bodyToWorld(v, pose)));
      }
      if (gap < 1e-6) best = { length, word, params, kind, obstacle: j, point };
    };
    // Visit every corner and side pair with the given three solvers.
    const scan = (fvv, fve, fev) => polys.forEach((poly, j) => {
      for (const v of body) {
        for (const o of poly) fvv(v, o, consider('VV', j, [v, o]));
        for (const [o1, o2] of edges(poly)) fve(v, o1, o2, consider('VE', j, [v, [o1, o2]]));
      }
      for (const [v1, v2] of edges(body)) for (const o of poly) fev(v1, v2, o, consider('EV', j, [[v1, v2], o]));
    });
    const finish = (b) => b && {
      length: b.length * rho,
      word: [...b.word].filter((c, i) => b.params[i] > 1e-6).join('') || '-',
      segments: b.params.map((t, i) => [b.word[i], t * rho]),
      kind: b.kind, obstacle: b.obstacle,
      point: [x0 + rho * (c0 * b.point[0] - s0 * b.point[1]), y0 + rho * (s0 * b.point[0] + c0 * b.point[1])],
    };
    scan(vv, ve, ev);
    const paper = finish(best);
    scan(cccVv, cccVe, cccEv);
    return { paper, all: finish(best) };
  }

  root.PolygonCar = { shortest, endPose, bodyToWorld, overlap, segDistance, edges };
})(typeof window !== 'undefined' ? window : globalThis);
