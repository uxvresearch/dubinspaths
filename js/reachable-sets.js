// Sets of positions reachable by a unit-speed vehicle with a free final heading.
// The start is at the origin with the heading along +x, and time equals length.
//
// Models:
//   {type: 'dubins', r}            forward vehicle with turning radius r
//   {type: 'asym', rL, rR}         different left and right turning radii
//   {type: 'rs', r}                forward and reverse (Reeds-Shepp)
//   {type: 'wind', r, wx, wy}      uniform wind slower than the vehicle
//   {type: 'sphere', r}            unit sphere, turn circle radius r <= 1/2
//
// Use on another page:
//   <script src="js/reachable-sets.js"></script>
//   ReachableSets.draw(ctx, {model: {type: 'dubins', r: 1}, t: 4,
//     toScreen: (x, y) => [sx, sy], pose: {x: 0, y: 0, th: 0},
//     mode: 'within' /* or 'exact' */, fill: 'rgba(63,193,190,0.25)', stroke: '#3fc1be'});

const ReachableSets = (() => {
  const TAU = 2 * Math.PI;
  const mod = a => { const m = ((a % TAU) + TAU) % TAU; return TAU - m < 1e-9 ? 0 : m; };

  const radii = m => m.type === 'asym' ? [m.rL, m.rR] : [m.r, m.r];

  // All turn-straight and turn-turn paths from the start to the point (x, y).
  // These contain the minimum-time path when the final heading is free.
  // visit(word, a, b): word index 0..5, first arc angle a, second length or angle b.
  function paths(rL, rR, x, y, visit) {
    for (let k = 0; k < 2; k++) {              // k = 0: first turn left
      const s = k ? -1 : 1, r1 = k ? rR : rL, r2 = k ? rL : rR;
      const vx = x, vy = y - s * r1, d2 = vx * vx + vy * vy;
      if (d2 >= r1 * r1 - 1e-12) {
        const l = Math.sqrt(Math.max(0, d2 - r1 * r1));
        const a = mod(Math.atan2(s * vy, vx) + Math.atan2(r1, l));
        visit(k, a, l, r1 * a + l);
      }
      const D = r1 + r2, d = Math.sqrt(d2);
      if (d < 1e-12) continue;
      let c = (D * D + d2 - r2 * r2) / (2 * D * d);
      if (Math.abs(c) > 1 + 1e-12) continue;
      c = Math.max(-1, Math.min(1, c));
      const g = Math.acos(c), dir = Math.atan2(vy, vx);
      for (let j = 0; j < 2; j++) {
        const beta = dir + (j ? -g : g), cb = Math.cos(beta), sb = Math.sin(beta);
        const a = mod(Math.atan2(cb, -s * sb));
        const c2x = D * cb, c2y = s * r1 + D * sb;
        const qx = r1 * cb, qy = s * r1 + r1 * sb;
        const b = mod(-s * (Math.atan2(y - c2y, x - c2x) - Math.atan2(qy - c2y, qx - c2x)));
        visit(2 + 2 * k + j, a, b, r1 * a + r2 * b);
      }
    }
  }

  // Segments are [curvature, signed length]; a negative length is reverse motion.
  function segments(rL, rR, word, a, b) {
    const k = word < 2 ? word : (word - 2) >> 1;
    const c1 = k ? -1 / rR : 1 / rL, r1 = k ? rR : rL;
    if (word < 2) return [[c1, r1 * a], [0, b]];
    return [[c1, r1 * a], [k ? 1 / rL : -1 / rR, (k ? rL : rR) * b]];
  }

  function forwardTime(rL, rR, x, y) {
    let T = Infinity, word = 0, a = 0, b = 0;
    paths(rL, rR, x, y, (w, p, q, len) => { if (len < T) { T = len; word = w; a = p; b = q; } });
    return { T, word, a, b };
  }

  // Forward and reverse. Candidates are a forward or reverse turn-straight or
  // turn-turn path, possibly preceded by one arc and a cusp.
  const N_ARC = 48;
  function reedsSheppTime(r, x, y, wantPath) {
    let best = { T: Infinity };
    for (const dir of [1, -1]) {               // direction after the cusp, if any
      const f = forwardTime(r, r, dir * x, y);
      if (f.T < best.T) best = { T: f.T, dir, f, arc: 0, s: 1 };
    }
    for (const s of [1, -1]) {                 // side of the first arc
      for (const d0 of [1, -1]) {              // direction of the first arc
        const tryArc = a => {
          const px = d0 * r * Math.sin(a), py = s * r * (1 - Math.cos(a)), th = d0 * s * a;
          const c = Math.cos(th), sn = Math.sin(th);
          const bx = c * (x - px) + sn * (y - py), by = -sn * (x - px) + c * (y - py);
          const f = forwardTime(r, r, -d0 * bx, by);
          if (r * a + f.T < best.T) best = { T: r * a + f.T, dir: -d0, f, arc: a, s, d0 };
          return r * a + f.T;
        };
        let aBest = 0, vBest = Infinity, da = Math.PI / N_ARC;
        for (let i = 1; i <= N_ARC; i++) {
          if (r * da * i >= best.T) break;
          const v = tryArc(da * i);
          if (v < vBest) { vBest = v; aBest = da * i; }
        }
        if (vBest > best.T + 2 * r * da) continue;
        for (let pass = 0; pass < 2; pass++) {
          const a0 = aBest;
          da /= 8;
          for (let i = -8; i <= 8; i++) {
            const a = a0 + i * da;
            if (a <= 0 || a > Math.PI) continue;
            const v = tryArc(a);
            if (v < vBest) { vBest = v; aBest = a; }
          }
        }
      }
    }
    if (wantPath) {
      // Negating every signed length mirrors a forward path in x.
      const tail = segments(r, r, best.f.word, best.f.a, best.f.b)
        .map(([k, l]) => [k, l * best.dir]);
      best.segs = best.arc ? [[best.s / r, best.d0 * r * best.arc], ...tail] : tail;
    }
    return best;
  }

  // Wind: the earliest s for which the point p - w s is reached in still air by
  // a turn-straight or turn-turn path of length exactly s. Each family is solved
  // as a root in the first turn angle a, which is continuous (a time step in s
  // can skip pairs of roots).
  const N_WIND = 64;
  function windTime(m, x, y) {
    const r = m.r, wx = m.wx, wy = m.wy, W2 = wx * wx + wy * wy;
    if (Math.hypot(x, y) < 1e-9) return { T: 0, word: 0, a: 0, b: 0 };
    let best = { T: Infinity };
    for (let k = 0; k < 2; k++) {
      const s = k ? -1 : 1;
      // turn then straight: the two coordinate equations are linear in the
      // straight length l, which is eliminated
      let l = 0;
      const straight = a => {
        const ca = Math.cos(a), sa = Math.sin(a);
        const X = x - wx * r * a - r * sa, Y = s * (y - wy * r * a - s * r) + r * ca;
        const ux = ca + wx, uy = sa + s * wy;
        l = (X * ux + Y * uy) / (ux * ux + uy * uy);
        return X * uy - Y * ux;
      };
      scan(straight, a => { if (l >= -1e-9 && r * a + Math.max(0, l) < best.T) best = { T: r * a + Math.max(0, l), word: k, a, b: Math.max(0, l) }; }, r * TAU);
      // turn then opposite turn: the distance to the second center gives a
      // quadratic in s, and the second turn angle gives the residual
      for (const root of [-1, 1]) {
        let T = 0, b = 0;
        const turns = a => {
          const c2x = 2 * r * Math.sin(a), c2y = s * r - 2 * s * r * Math.cos(a);
          const vx = x - c2x, vy = y - c2y, vw = vx * wx + vy * wy, v2 = vx * vx + vy * vy - r * r;
          if (W2 < 1e-12) return NaN;
          const disc = vw * vw - W2 * v2;
          if (disc < 0) return NaN;
          T = (vw + root * Math.sqrt(disc)) / W2;
          b = mod(-s * (Math.atan2(vy - wy * T, vx - wx * T) - Math.atan2(s * r * Math.cos(a), -r * Math.sin(a))));
          const d = b - (T / r - a);
          return T < 0 ? NaN : d - TAU * Math.round(d / TAU);
        };
        scan(turns, a => { if (Math.abs(r * (a + b) - T) < 1e-6 && T < best.T) best = { T, word: 2 + 2 * k, a, b }; }, Math.PI);
      }
    }
    return best;
  }

  // Calls hit(a) at each sign change of f on [0, 2 pi]; changes of more than
  // jump are discontinuities. Where f is defined on only one end of a step, the
  // edge of its domain is located first. Samples are closer near a = 0.
  function scan(f, hit, jump) {
    const bracket = (lo, hi, fl, fh) => {
      if (!(fl > 0 && fh <= 0 || fl < 0 && fh >= 0) || Math.abs(fh - fl) >= jump) return;
      for (let n = 0; n < 34; n++) {
        const mid = (lo + hi) / 2, v = f(mid);
        if (v === v && (v > 0) === (fl > 0)) lo = mid; else hi = mid;
      }
      f(hi); hit(hi);
    };
    const edge = (inside, outside) => {
      for (let n = 0; n < 30; n++) {
        const mid = (inside + outside) / 2, v = f(mid);
        if (v === v) inside = mid; else outside = mid;
      }
      return inside;
    };
    let a0 = 0, f0 = f(0);
    for (let i = 1; i <= N_WIND; i++) {
      const u = i / N_WIND, a1 = TAU * u * (u + 0.25) / 1.25, f1 = f(a1);
      if (f0 === 0) { f(a0); hit(a0); }
      else if (f0 === f0 && f1 === f1) bracket(a0, a1, f0, f1);
      else if (f0 === f0) { const e = edge(a0, a1); bracket(a0, e, f0, f(e)); }
      else if (f1 === f1) { const e = edge(a1, a0); bracket(e, a1, f(e), f1); }
      a0 = a1; f0 = f1;
    }
  }

  // Minimum time to (x, y), with the path as segments in the air-relative frame.
  function minTime(model, x, y) {
    if (model.type === 'rs') { const p = reedsSheppTime(model.r, x, y, true); return { T: p.T, segs: p.segs }; }
    const [rL, rR] = radii(model);
    const calm = model.type === 'wind' && !model.wx && !model.wy;
    const p = model.type === 'wind' && !calm ? windTime(model, x, y) : forwardTime(rL, rR, x, y);
    return { T: p.T, segs: p.T < Infinity ? segments(rL, rR, p.word, p.a, p.b) : [] };
  }

  // Positions along a list of segments, including wind drift.
  function trace(model, segs, step = 0.05) {
    let x = 0, y = 0, th = 0, t = 0;
    const wx = model.wx || 0, wy = model.wy || 0, pts = [{ x, y, th, t }];
    for (const [k, len] of segs) {
      const n = Math.ceil(Math.abs(len) / step);
      for (let i = 0; i < n; i++) {
        const h = len / n;
        if (k) { x += (Math.sin(th + k * h) - Math.sin(th)) / k; y -= (Math.cos(th + k * h) - Math.cos(th)) / k; th += k * h; }
        else { x += h * Math.cos(th); y += h * Math.sin(th); }
        t += Math.abs(h);
        pts.push({ x: x + wx * t, y: y + wy * t, th, t });
      }
    }
    return pts;
  }

  // Minimum-time field on an nx by ny grid over box = [xmin, xmax, ymin, ymax].
  // Row 0 is ymin. Values above tMax are not needed and may be Infinity.
  function timeField(model, box, nx, ny) {
    const [x0, x1, y0, y1] = box, T = new Float32Array(nx * ny), [rL, rR] = radii(model);
    const memo = model.type === 'rs' ? new Map() : null;
    for (let j = 0; j < ny; j++) {
      const y = y0 + (y1 - y0) * (j + 0.5) / ny;
      for (let i = 0; i < nx; i++) {
        const x = x0 + (x1 - x0) * (i + 0.5) / nx;
        let v;
        if (memo) {                            // symmetric about both axes
          const key = Math.round(Math.abs(x) * 1e6) * 1e8 + Math.round(Math.abs(y) * 1e6);
          v = memo.get(key);
          if (v === undefined) { v = reedsSheppTime(model.r, Math.abs(x), Math.abs(y)).T; memo.set(key, v); }
        } else if (model.type === 'wind' && (model.wx || model.wy)) v = windTime(model, x, y).T;
        else v = forwardTime(rL, rR, x, y).T;
        T[j * nx + i] = v;
      }
    }
    if (model.type === 'wind') despeckle(T, nx, ny);
    return T;
  }

  // A root that only grazes zero can be missed at an isolated grid point. Such a
  // point takes the middle value of its neighbors.
  function despeckle(T, nx, ny) {
    for (let j = 1; j < ny - 1; j++) {
      for (let i = 1; i < nx - 1; i++) {
        const p = j * nx + i, v = [T[p - 1], T[p + 1], T[p - nx], T[p + nx]].sort((a, b) => a - b);
        if (T[p] > v[2] + 0.5) T[p] = v[1];
      }
    }
  }

  // The set at exactly time t, as a union of triangles (flat array, six numbers
  // each, all with the same orientation). The triangles are images of the
  // parameters of turn-straight-turn and turn-turn-turn paths of length t.
  // With reverse motion, unused time can be spent driving back and forth, so
  // the set at exactly t equals the set within t (no triangles are returned).
  function exactTriangles(model, t, n = 44) {
    const out = [];
    if (model.type === 'rs' || model.type === 'sphere' || t <= 0) return out;
    const [rL, rR] = radii(model), sx = (model.wx || 0) * t, sy = (model.wy || 0) * t;
    const gx = new Float64Array((n + 1) * (n + 1)), gy = new Float64Array((n + 1) * (n + 1));
    const tri = (i, j, k) => {
      const ax = gx[i], ay = gy[i], bx = gx[j], by = gy[j], cx = gx[k], cy = gy[k];
      const area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
      if (area > 0) out.push(ax, ay, bx, by, cx, cy); else if (area < 0) out.push(ax, ay, cx, cy, bx, by);
    };
    const words = [[1, 0, 1], [1, 0, -1], [-1, 0, 1], [-1, 0, -1], [1, -1, 1], [-1, 1, -1]];
    const curv = s => s > 0 ? 1 / rL : s < 0 ? -1 / rR : 0;
    for (const w of words) {
      const l1max = Math.min(t, TAU * (w[0] > 0 ? rL : rR));
      for (let i = 0; i <= n; i++) {
        const l1 = l1max * i / n;
        for (let j = 0; j <= n; j++) {
          const l2 = (t - l1) * j / n, lens = [l1, l2, t - l1 - l2];
          let x = 0, y = 0, th = 0;
          for (let q = 0; q < 3; q++) {
            const k = curv(w[q]), h = lens[q];
            if (k) { x += (Math.sin(th + k * h) - Math.sin(th)) / k; y -= (Math.cos(th + k * h) - Math.cos(th)) / k; th += k * h; }
            else { x += h * Math.cos(th); y += h * Math.sin(th); }
          }
          gx[i * (n + 1) + j] = x + sx; gy[i * (n + 1) + j] = y + sy;
        }
      }
      for (let i = 0; i < n; i++) {
        for (let j = 0; j < n; j++) {
          const p = i * (n + 1) + j, q = p + n + 1;
          tri(p, q, q + 1); tri(p, q + 1, p + 1);
        }
      }
    }
    return out;
  }

  // ---------- unit sphere ----------
  // Start at (1,0,0) heading (0,1,0). Candidate paths are turn-great circle and
  // turn-turn (Kumar et al., r <= 1/2).
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  function rotate(v, a, phi) {                 // Rodrigues formula, unit axis a
    const c = Math.cos(phi), s = Math.sin(phi), k = dot(a, v) * (1 - c), w = cross(a, v);
    return [v[0] * c + w[0] * s + a[0] * k, v[1] * c + w[1] * s + a[1] * k, v[2] * c + w[2] * s + a[2] * k];
  }
  // Angles phi in [0, 2 pi) with (rotation of p by -s phi about c) . n = value.
  function turnAngles(c, p, s, n, value) {
    const cp = dot(c, p), cn = dot(c, n);
    const A = cp * cn - value, B = dot(p, n) - cp * cn, C = -s * dot(cross(c, p), n);
    const R = Math.hypot(B, C);
    if (R < 1e-12 || Math.abs(A) > R + 1e-12) return [];
    const u = Math.atan2(C, B), v = Math.acos(Math.max(-1, Math.min(1, -A / R)));
    return [mod(u + v), mod(u - v)];
  }
  const centers = r => { const h = Math.sqrt(1 - r * r); return [[h, 0, r], [h, 0, -r]]; };

  function sphereTime(r, p) {
    const X = [1, 0, 0], T = [0, 1, 0], N = [0, 0, 1], cs = centers(r), h = Math.sqrt(1 - r * r);
    let best = { T: p[0] > 1 - 1e-12 ? 0 : Infinity, segs: [] };
    for (let k = 0; k < 2; k++) {
      const s = k ? -1 : 1, c = cs[k], c2 = cs[1 - k];
      for (const a of turnAngles(c, p, s, N, 0)) {      // turn, then great circle
        const q = rotate(p, c, -s * a), g = mod(Math.atan2(dot(q, T), dot(q, X)));
        if (r * a + g < best.T) best = { T: r * a + g, segs: [[s, r * a], [0, g]] };
      }
      for (const a of turnAngles(c, p, s, c2, h)) {     // turn, then opposite turn
        const q = rotate(p, c, -s * a);
        const u = [X[0] - h * c2[0], X[1] - h * c2[1], X[2] - h * c2[2]];
        const w = [q[0] - h * c2[0], q[1] - h * c2[1], q[2] - h * c2[2]];
        const b = mod(-s * Math.atan2(dot(c2, cross(u, w)), dot(u, w)));
        if (r * a + r * b < best.T) best = { T: r * a + r * b, segs: [[s, r * a], [-s, r * b]] };
      }
    }
    return best;
  }

  // Positions along a path on the sphere. Segments are [turn sign, arc length].
  function traceSphere(r, segs, step = 0.03) {
    let X = [1, 0, 0], T = [0, 1, 0], t = 0;
    const pts = [{ p: X, t }], h = Math.sqrt(1 - r * r);
    for (const [s, len] of segs) {
      const N = cross(X, T), n = Math.ceil(len / step);
      const axis = s ? [h * X[0] + s * r * N[0], h * X[1] + s * r * N[1], h * X[2] + s * r * N[2]] : N;
      const rate = s ? s / r : 1, X0 = X, T0 = T;
      for (let i = 1; i <= n; i++) {
        X = rotate(X0, axis, rate * len * i / n);
        pts.push({ p: X, t: t + len * i / n });
      }
      if (n) T = rotate(T0, axis, rate * len);
      t += len;
    }
    return pts;
  }

  // ---------- drawing for other pages ----------
  const cache = new Map();
  function draw(ctx, { model, t, toScreen, pose = { x: 0, y: 0, th: 0 }, mode = 'within', fill = 'rgba(11,83,148,0.18)', stroke = '#0b5394', lineWidth = 2 }) {
    if (model.type === 'sphere' || t <= 0) return;
    const c = Math.cos(pose.th), s = Math.sin(pose.th);
    // wind is given in world axes
    const m = model.type === 'wind' ? { ...model, wx: c * model.wx + s * model.wy, wy: -s * model.wx + c * model.wy } : model;
    const scr = (x, y) => toScreen(pose.x + c * x - s * y, pose.y + s * x + c * y);
    let tris;
    if (mode === 'exact' && m.type !== 'rs') tris = exactTriangles(m, t);
    else {
      // within t: squares of a time field on which the minimum time is at most t
      const H = t * (1 + Math.hypot(m.wx || 0, m.wy || 0)) + 0.1, n = 160;
      const key = JSON.stringify(m) + '|' + t;   // one field per model and time
      if (!cache.has(key)) {
        if (cache.size > 20) cache.clear();
        const T = timeField(m, [-H, H, -H, H], n, n), list = [], d = 2 * H / n;
        for (let j = 0; j < n; j++) {
          for (let i = 0; i < n; i++) {
            if (!(T[j * n + i] <= t)) continue;
            let e = i; while (e + 1 < n && T[j * n + e + 1] <= t) e++;
            const x0 = -H + i * d, x1 = -H + (e + 1) * d, y0 = -H + j * d, y1 = y0 + d;
            list.push(x0, y0, x1, y0, x1, y1, x0, y0, x1, y1, x0, y1);
            i = e;
          }
        }
        cache.set(key, list);
      }
      tris = cache.get(key);
    }
    paint(ctx, tris, scr, fill, stroke, lineWidth);
  }

  // Outline first, then fill on top, so that only the outer edge of the union
  // (and the edges of any holes) keeps the outline.
  let layer = null;
  function paint(ctx, tris, scr, fill, stroke, lineWidth) {
    const path = new Path2D();
    for (let i = 0; i < tris.length; i += 6) {
      const a = scr(tris[i], tris[i + 1]), b = scr(tris[i + 2], tris[i + 3]), c = scr(tris[i + 4], tris[i + 5]);
      path.moveTo(a[0], a[1]); path.lineTo(b[0], b[1]); path.lineTo(c[0], c[1]); path.closePath();
    }
    if (!layer) layer = document.createElement('canvas');
    layer.width = ctx.canvas.width; layer.height = ctx.canvas.height;
    const g = layer.getContext('2d');
    g.setTransform(ctx.getTransform());
    g.lineJoin = 'round';
    g.strokeStyle = stroke; g.lineWidth = 2 * lineWidth; g.stroke(path);
    g.globalCompositeOperation = 'destination-out'; g.fill(path);
    g.globalCompositeOperation = 'source-over';
    ctx.fillStyle = fill; ctx.fill(path);
    ctx.save(); ctx.setTransform(1, 0, 0, 1, 0, 0); ctx.drawImage(layer, 0, 0); ctx.restore();
  }

  return { minTime, trace, timeField, exactTriangles, paint, draw, sphereTime, traceSphere };
})();

if (typeof module !== 'undefined') module.exports = ReachableSets;
