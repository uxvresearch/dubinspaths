// Interactive reachable set for one planar vehicle model. Mounts into each
// <div class="reach-embed" data-model="..."></div>. The start is at the origin
// with the heading along +x and the final heading is free. A field of the
// minimum cost to each grid point is computed once for each parameter set, and
// the slider thresholds that field.
//
// Requires js/reachable-sets.js for the dubins, rs, asym, wind, and robust
// models, and the page's own solver for diff, clothoid, decaying, and
// multiradius.

const ReachEmbed = (() => {
  const TAU = 2 * Math.PI, N = 200;            // grid cells per side

  // ---------- minimum-cost grid ----------
  function makeField(H) {
    const T = new Float32Array(N * N).fill(Infinity), k = N / (2 * H);
    // Lower the cost of every cell whose center is in the triangle. Vertices
    // are (x, y, cost) and the cost is interpolated linearly.
    function tri(x0, y0, c0, x1, y1, c1, x2, y2, c2) {
      const ax = (x0 + H) * k - 0.5, ay = (y0 + H) * k - 0.5;
      const bx = (x1 + H) * k - 0.5, by = (y1 + H) * k - 0.5;
      const cx = (x2 + H) * k - 0.5, cy = (y2 + H) * k - 0.5;
      const det = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay);
      if (!(Math.abs(det) > 1e-12)) return;
      const i0 = Math.max(0, Math.ceil(Math.min(ax, bx, cx) - 1e-9)), i1 = Math.min(N - 1, Math.floor(Math.max(ax, bx, cx) + 1e-9));
      const j0 = Math.max(0, Math.ceil(Math.min(ay, by, cy) - 1e-9)), j1 = Math.min(N - 1, Math.floor(Math.max(ay, by, cy) + 1e-9));
      for (let j = j0; j <= j1; j++) {
        for (let i = i0; i <= i1; i++) {
          const u = ((i - ax) * (cy - ay) - (cx - ax) * (j - ay)) / det;
          const v = ((bx - ax) * (j - ay) - (i - ax) * (by - ay)) / det;
          if (u < -1e-6 || v < -1e-6 || u + v > 1 + 1e-6) continue;
          const c = c0 + u * (c1 - c0) + v * (c2 - c0);
          if (c < T[j * N + i]) T[j * N + i] = c;
        }
      }
    }
    // Sheet between two neighboring paths, each a flat list x, y, cost.
    function strip(a, b) {
      const n = Math.min(a.length, b.length);
      for (let q = 3; q < n; q += 3) {
        tri(a[q - 3], a[q - 2], a[q - 1], a[q], a[q + 1], a[q + 2], b[q], b[q + 1], b[q + 2]);
        tri(a[q - 3], a[q - 2], a[q - 1], b[q], b[q + 1], b[q + 2], b[q - 3], b[q - 2], b[q - 1]);
      }
    }
    return { T, H, tri, strip };
  }

  // All paths of up to three segments. step(q, type, u) returns the state after
  // a segment of cost u, and cap(q, type) is the largest cost of that segment.
  function* threeSegments(F, C, types, q0, step, cap, n) {
    const column = (q, type, used) => {
      const m = Math.min(cap(q, type), C - used), out = [];
      for (let k = 0; k <= n; k++) {
        const u = m * k / n, e = step(q, type, u);
        out.push(e.x, e.y, used + u);
      }
      return out;
    };
    let done = 0;
    const total = types.length * (types.length - 1) ** 2;
    for (const a of types) for (const b of types) {
      if (b === a) continue;
      for (const c of types) {
        if (c === b) continue;
        const ma = Math.min(cap(q0, a), C);
        for (let i = 0; i <= n; i++) {
          const u1 = ma * i / n, q1 = step(q0, a, u1), mb = Math.min(cap(q1, b), C - u1);
          let prev = null;
          for (let j = 0; j <= n; j++) {
            const u2 = mb * j / n, col = column(step(q1, b, u2), c, u1 + u2);
            if (prev) F.strip(prev, col);
            prev = col;
          }
          yield done / total;
        }
        done++;
      }
    }
  }

  // Move along an arc of curvature k (zero for a line) with length s.
  function move(q, k, s) {
    if (!k) return { x: q.x + s * Math.cos(q.th), y: q.y + s * Math.sin(q.th), th: q.th };
    const th = q.th + k * s;
    return { x: q.x + (Math.sin(th) - Math.sin(q.th)) / k, y: q.y - (Math.cos(th) - Math.cos(q.th)) / k, th };
  }
  const ORIGIN = { x: 0, y: 0, th: 0 };

  // Field from an exact point-by-point minimum time, a few rows at a time.
  function* fromReachableSets(model, H) {
    const F = makeField(H), d = 2 * H / N;
    if (model.type === 'wind') {
      for (let j = 0; j < N; j += 8) {
        F.T.set(ReachableSets.timeField(model, [-H, H, -H + j * d, -H + (j + 8) * d], N, 8), j * N);
        yield j / N;
      }
    } else {                                   // symmetric about the x axis, or nearly
      const sym = model.type !== 'asym';
      for (let j = sym ? N / 2 : 0; j < N; j += 4) {
        const rows = ReachableSets.timeField(model, [-H, H, -H + j * d, -H + (j + 4) * d], N, 4);
        F.T.set(rows, j * N);
        if (sym) for (let r = 0; r < 4; r++) F.T.set(rows.subarray(r * N, (r + 1) * N), (N - 1 - j - r) * N);
        yield sym ? (2 * j - N) / N : j / N;
      }
    }
    return F;
  }

  // ---------- models ----------
  // aria is the plain-text label, for labels that contain LaTeX
  const P = (key, label, min, max, step, value, aria) => ({ key, label, min, max, step, value, aria });
  const RADIUS = P('r', 'Turning radius', 0.5, 2, 0.05, 1);
  const TIME = { label: 'Time', max: 8, value: 4, half: () => 8.6 };

  // Turns at full speed (radius 1) or lower speed (radius v) and a line at full
  // speed. Every turn has a rate of one, so a turn of angle u takes the time u.
  function speedModel(speeds, vmin, C, H, n) {
    const F = makeField(H), types = ['S'];
    for (const v of speeds) types.push({ v, k: 1 / v }, { v, k: -1 / v });
    const step = (q, s, u) => s === 'S' ? move(q, 0, u) : move(q, s.k, s.v * u);
    const cap = (q, s) => s === 'S' ? C : TAU;
    return (function* () { yield* threeSegments(F, C, types, ORIGIN, step, cap, n); return F; })();
  }

  const MODELS = {
    dubins: {
      ...TIME, params: [RADIUS],
      note: 'Speed is one. The set contains every position reached within the selected time.',
      build: p => fromReachableSets({ type: 'dubins', r: p.r }, 8.6),
    },
    rs: {
      ...TIME, params: [RADIUS],
      note: 'Speed is one in forward or reverse. The set contains every position reached within the selected time.',
      build: p => fromReachableSets({ type: 'rs', r: p.r }, 8.6),
    },
    asym: {
      ...TIME, params: [P('rL', 'Left turning radius', 0.5, 2.5, 0.05, 1), P('rR', 'Right turning radius', 0.5, 2.5, 0.05, 2)],
      note: 'Speed is one. The set contains every position reached within the selected time.',
      build: p => fromReachableSets({ type: 'asym', rL: p.rL, rR: p.rR }, 8.6),
    },
    wind: {
      ...TIME, half: () => 13,
      params: [RADIUS, P('w', 'Wind speed (airspeed is 1)', 0, 0.8, 0.01, 0.4), P('dir', 'Wind direction (deg)', -180, 180, 5, 90)],
      note: 'The wind direction is measured counterclockwise from the initial heading. The set contains every ground position reached within the selected time.',
      build: p => fromReachableSets({ type: 'wind', r: p.r, wx: p.w * Math.cos(p.dir * Math.PI / 180), wy: p.w * Math.sin(p.dir * Math.PI / 180) }, 13),
    },
    robust: {
      ...TIME, label: 'Planned path length',
      params: [P('r', 'Nominal turning radius', 0.3, 1.5, 0.05, 0.9), P('eps', 'Disturbance bound (airspeed is 1)', 0, 0.6, 0.01, 0.3)],
      note: 'The set contains every position that has a path of at most the selected length with the enlarged radius \\(r(1 + \\epsilon)^2\\). It is a set in path length, not in time, because the flight time depends on the unknown disturbance.',
      build: p => fromReachableSets({ type: 'dubins', r: p.r * (1 + p.eps) ** 2 }, 8.6),
    },
    weighted: {
      label: 'Cost', max: 10, value: 5, half: () => 10.6,
      params: [P('rl', 'Left turning radius', 0.3, 2.5, 0.05, 1), P('rr', 'Right turning radius', 0.3, 2.5, 0.05, 1),
        P('mul', 'Left turn penalty', 0, 4, 0.05, 1), P('mur', 'Right turn penalty', 0, 4, 0.05, 1)],
      note: 'The set contains every position reached with cost (length plus weighted turn angles) at most the selected value. It is computed numerically from paths of up to three arcs and lines.',
      build(p) {
        const F = makeField(10.6), rate = { L: p.rl + p.mul, R: p.rr + p.mur, S: 1 };
        const step = (q, s, u) => s === 'S' ? move(q, 0, u)
          : s === 'L' ? move(q, 1 / p.rl, p.rl * u / rate.L) : move(q, -1 / p.rr, p.rr * u / rate.R);
        const cap = (q, s) => s === 'S' ? 10 : TAU * rate[s];
        return (function* () { yield* threeSegments(F, 10, ['L', 'S', 'R'], ORIGIN, step, cap, 40); return F; })();
      },
    },
    variable: {
      ...TIME, params: [P('rho', 'Speed ratio \\(v_{\\min} / v_{\\max}\\)', 0.05, 0.95, 0.01, 0.3, 'Speed ratio vmin / vmax')],
      note: 'Maximum speed and the turning radius at that speed are one. The set is computed numerically from paths of up to three segments (turns at minimum or maximum speed and lines at maximum speed).',
      build: p => speedModel([1, p.rho], p.rho, 8, 8.6, 24),
    },
    multispeed: {
      ...TIME, params: [P('vmin', 'Minimum speed', 0.05, 0.95, 0.01, 0.3), P('k', 'Number of speeds', 2, 3, 1, 2)],
      note: 'Maximum speed and maximum turn rate are one. The set is computed numerically from paths of up to three segments, each with one of the allowed speeds (the line is at maximum speed).',
      build: p => speedModel(p.k === 3 ? [1, (1 + p.vmin) / 2, p.vmin] : [1, p.vmin], p.vmin, 8, 8.6, p.k === 3 ? 18 : 24),
    },
    decaying: {
      label: 'Fraction of initial speed lost', max: 0.3, value: 0.15, half: null,
      params: [P('k', 'Speed decay \\(k\\)', 0.01, 0.08, 0.001, 0.02, 'Speed decay k'), P('d', 'Turning decay \\(d\\)', 0, 0.15, 0.001, 0.06, 'Turning decay d')],
      note: 'The initial speed and turning radius are one. The set contains every position reached before the selected fraction of speed is lost. It is computed numerically from paths of up to three arcs and lines.',
      build(p) {
        const C = 0.3, H = 1.05 * (1 - (1 - C) ** 2) / (2 * p.k), F = makeField(H);
        const step = (q, s, u) => {
          if (s === 'S') return DecayingSpeed.straight(q, (q.v * q.v - (q.v - u) ** 2) / (2 * p.k), p.k);
          return DecayingSpeed.turn(q, s === 'L' ? 1 : -1, u / (p.k + p.d), p.k, p.d);
        };
        const cap = (q, s) => s === 'S' ? q.v : Math.min(q.v, TAU * (p.k + p.d));
        return (function* () { yield* threeSegments(F, C, ['L', 'S', 'R'], { ...ORIGIN, v: 1 }, step, cap, 40); return F; })();
      },
    },
    diff: {
      ...TIME, half: () => 8.6, params: [P('b', 'Half width \\(b\\)', 0.2, 1.5, 0.05, 0.5, 'Half width b')],
      note: 'The wheel speeds are at most one. The set is computed numerically by taking the minimum time over sampled final headings.',
      build(p) {
        const H = 8.6, F = makeField(H), d = 2 * H / N, M = 72;
        return (function* () {
          for (let j = N / 2; j < N; j++) {
            for (let i = N / 2; i < N; i++) {
              const x = -H + (i + 0.5) * d, y = -H + (j + 0.5) * d;
              let best = Infinity;
              // skip points that are too far to reach within the slider range
              if (Math.hypot(x, y) <= 8) for (let h = 0; h < M; h++) {
                const t = DiffDrive.solve(ORIGIN, { x, y, th: -Math.PI + TAU * h / M }, p.b).time;
                if (t < best) best = t;
              }
              // symmetric about both axes
              for (const [a, b] of [[i, j], [N - 1 - i, j], [i, N - 1 - j], [N - 1 - i, N - 1 - j]]) F.T[b * N + a] = best;
            }
            yield (j - N / 2) / (N / 2);
          }
          return F;
        })();
      },
    },
    clothoid: {
      ...TIME, label: 'Path length',
      params: [P('r', 'Minimum turning radius', 0.4, 2, 0.05, 1), P('smax', 'Maximum sharpness', 0.2, 5, 0.05, 1)],
      note: 'The set contains the positions covered within the selected length by the continuous-curvature turns and lines of this page (speed is one). It is computed numerically, and the true reachable set may be larger.',
      build(p) {
        const H = 8.6, C = 8, F = makeField(H), c = Clothoid.circle(1 / p.r, p.smax), n = 48;
        // poses of one turn from the origin, at equal fractions of its length
        const turnPath = (delta, side) => {
          const segs = Clothoid.turn(delta, side, c), len = segs.reduce((a, s) => a + s.len, 0);
          const poses = [ORIGIN];
          let q = ORIGIN, seg = 0, at = 0;
          for (let i = 1; i <= n; i++) {
            let left = len / n;
            while (left > 1e-12 && seg < segs.length) {
              const g = segs[seg], h = Math.min(left, g.len - at);
              if (h > 0) q = Clothoid.advance(q, g.k + g.c * at, g.c, h);
              at += h; left -= h;
              if (at >= g.len - 1e-12) { seg++; at = 0; }
            }
            poses.push(q);
          }
          return { len, poses };
        };
        // a turn placed at pose q after length s0, as x, y, cost
        const place = (t, q, s0) => {
          const co = Math.cos(q.th), si = Math.sin(q.th), out = [];
          t.poses.forEach((e, i) => {
            const s = s0 + t.len * i / n;
            if (s <= C + 0.6) out.push(q.x + co * e.x - si * e.y, q.y + si * e.x + co * e.y, s);
          });
          return out;
        };
        const near = (a, b) => Math.abs(a.len - b.len) < 0.6 && Math.hypot(a.poses[n].x - b.poses[n].x, a.poses[n].y - b.poses[n].y) < 1;
        return (function* () {
          const M = 96, L = 40, turns = {};
          for (const side of [1, -1]) {
            turns[side] = [];
            for (let i = 0; i <= M; i++) turns[side].push(turnPath(1e-6 + (TAU - 2e-6) * i / M, side));
            yield 0;
          }
          let done = 0;
          for (const s1 of [1, -1]) {
            let prevLine = null;
            for (let i = 0; i <= M; i += 1) {
              const a = turns[s1][i], end = a.poses[n];
              if (i && near(a, turns[s1][i - 1])) F.strip(place(turns[s1][i - 1], ORIGIN, 0), place(a, ORIGIN, 0));
              const line = [], m = Math.max(0, C - a.len);
              for (let j = 0; j <= L; j++) {
                const q = move(end, 0, m * j / L);
                line.push(q.x, q.y, a.len + m * j / L);
              }
              if (prevLine && near(a, turns[s1][i - 1])) F.strip(prevLine, line);
              prevLine = line;
              // second turn after the line
              if (i % 3 === 0) for (const s2 of [1, -1]) for (let k = 0; k <= M; k += 4) {
                let prev = null;
                for (let j = 0; j <= L; j += 1) {
                  const q = move(end, 0, m * j / L), col = place(turns[s2][k], q, a.len + m * j / L);
                  if (prev) F.strip(prev, col);
                  prev = col;
                }
              }
              yield done++ / (2 * M + 2);
            }
          }
          return F;
        })();
      },
    },
    multiradius: {
      label: 'Travel time (s)', max: 30, value: 15, half: null, unit: ' s',
      params: [P('n', 'Number of radii', 2, 20, 1, 10), P('accel', 'Acceleration (\\(\\text{m/s}^2\\))', 0.5, 6, 0.1, 2.6, 'Acceleration (m/s^2)'), P('decel', 'Deceleration (\\(\\text{m/s}^2\\))', 0.5, 8, 0.1, 4, 'Deceleration (m/s^2)')],
      note: 'The initial speed is that of the first turn. The set is computed numerically from the turn, straight, turn paths of this page, with the radius of each turn chosen separately.',
      build(p) {
        const par = { ...MultiRadius.PAPER, ...p }, radii = MultiRadius.radiiSet(par), C = 30;
        const H = 1.05 * C * par.vMax, F = makeField(H), n = 24;
        const last = [radii[0], radii[radii.length >> 1], radii[radii.length - 1]];
        return (function* () {
          let done = 0;
          for (const s1 of [1, -1]) for (const s3 of [1, -1]) for (const r1 of radii) {
            const v1 = MultiRadius.speed(r1, par), amax = Math.min(TAU, C * v1 / r1);
            // turn then line, with the first turn angle varying
            let prevLine = null;
            for (let i = 0; i <= 2 * n; i++) {
              const a1 = amax * i / (2 * n), q1 = move(ORIGIN, s1 / r1, r1 * a1), line = [];
              const lmax = Math.max(0, C - r1 * a1 / v1) * par.vMax;
              for (let j = 0; j <= n; j++) {
                const l = lmax * (j / n) ** 1.5, q2 = move(q1, 0, l);
                line.push(q2.x, q2.y, MultiRadius.travelTime([r1 * a1, l, 0], r1, par.rMax, par).time);
              }
              if (prevLine) F.strip(prevLine, line);
              prevLine = line;
            }
            for (const r3 of last) {
              for (let i = 0; i <= n; i++) {
                const a1 = amax * i / n, q1 = move(ORIGIN, s1 / r1, r1 * a1);
                const lmax = Math.max(0, C - r1 * a1 / v1) * par.vMax;
                let prev = null;
                for (let j = 0; j <= n; j++) {
                  const l = lmax * (j / n) ** 1.5, q2 = move(q1, 0, l), col = [];
                  for (let k = 0; k <= n; k++) {
                    const a3 = TAU * k / n, q3 = move(q2, s3 / r3, r3 * a3);
                    // with no second turn the line has no final speed to meet
                    const seg = [r1 * a1, l, r3 * a3];
                    const t = MultiRadius.travelTime(seg, r1, k ? r3 : par.rMax, par).time;
                    col.push(q3.x, q3.y, t);
                  }
                  if (prev) F.strip(prev, col);
                  prev = col;
                }
              }
              yield done / (4 * radii.length * 3);
              done++;
            }
          }
          return F;
        })();
      },
    },
  };

  // ---------- page interface ----------
  function mount(root) {
    const m = MODELS[root.dataset.model];
    if (!m) return;
    const el = (tag, attrs, parent, text) => {
      const e = document.createElement(tag);
      for (const key in attrs) e.setAttribute(key, attrs[key]);
      if (text !== undefined) e.textContent = text;
      if (parent) parent.appendChild(e);
      return e;
    };
    el('p', {}, root, 'The start is at the center with the heading to the right, and the final heading is free. ' + m.note);
    const wrap = el('div', { class: 'viz-wrap' }, root), layout = el('div', { class: 'viz-layout' }, wrap);
    const canvas = el('canvas', { class: 'reach-canvas', style: 'width:100%;height:auto' }, layout), side = el('div', { class: 'controls' }, layout);
    const slider = (label, s, onInput) => {
      const box = el('div', { class: 'control' }, side), lab = el('label', {}, box);
      el('span', {}, lab, label);
      lab.append(' ');
      const val = el('span', { class: 'val' }, lab, String(s.value));
      const input = el('input', { type: 'range', min: s.min, max: s.max, step: s.step, 'aria-label': s.aria || label }, box);
      input.value = s.value;
      input.addEventListener('input', () => { val.textContent = input.value; onInput(+input.value); });
      return { input, val };
    };
    let t = m.value, field = null, job = 0, playing = false, visible = false, started = false, last = 0, wait;
    const values = {};
    const time = slider(m.label, { min: 0, max: m.max, step: m.max / 400, value: m.value }, v => { t = v; playing = false; button.textContent = 'Play'; draw(); });
    const row = el('div', { class: 'btn-row' }, side);
    const button = el('button', { class: 'btn secondary', type: 'button' }, row, 'Play');
    for (const p of m.params) {
      values[p.key] = p.value;
      slider(p.label, p, v => { values[p.key] = v; clearTimeout(wait); wait = setTimeout(compute, 250); });
    }
    const status = el('p', { class: 'hint', role: 'status' }, side, '');

    function compute() {
      const mine = ++job, gen = m.build({ ...values });
      started = true; field = null; draw();
      (function slice() {
        if (mine !== job) return;
        const end = performance.now() + 30;
        let r;
        do { r = gen.next(); } while (!r.done && performance.now() < end);
        if (r.done) { field = r.value; status.textContent = ''; draw(); return; }
        status.textContent = 'Computing ' + Math.round(100 * Math.max(0, r.value)) + '%';
        setTimeout(slice, 0);
      })();
    }

    const layer = document.createElement('canvas');
    function draw() {
      const w = canvas.clientWidth;
      if (!w) return;
      const dpr = Math.min(2, window.devicePixelRatio || 1), px = Math.round(w * dpr);
      if (canvas.width !== px) canvas.width = canvas.height = px;
      const ctx = canvas.getContext('2d');
      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.clearRect(0, 0, px, px);
      const H = field ? field.H : (m.half ? m.half() : 1), s = px / (2 * H);
      if (field) {
        // grid lines
        const step = [0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000].find(d => 2 * H / d <= 14) || 2000;
        ctx.strokeStyle = '#ddd8cc'; ctx.lineWidth = 1; ctx.beginPath();
        for (let g = -Math.floor(H / step) * step; g <= H; g += step) {
          const a = px / 2 + g * s;
          ctx.moveTo(a, 0); ctx.lineTo(a, px); ctx.moveTo(0, a); ctx.lineTo(px, a);
        }
        ctx.stroke();
        paintSet(ctx, px);
        ctx.fillStyle = '#444'; ctx.font = 13 * dpr + 'px serif';
        ctx.fillText('grid: ' + step + (m.unit ? ' m' : ''), 8 * dpr, px - 8 * dpr);
      }
      // vehicle
      const c = px / 2, a = 9 * dpr;
      ctx.fillStyle = '#a4450f'; ctx.beginPath();
      ctx.moveTo(c + 1.4 * a, c); ctx.lineTo(c - 0.7 * a, c - 0.8 * a); ctx.lineTo(c - 0.7 * a, c + 0.8 * a);
      ctx.fill();
    }

    // Fill where the interpolated cost is at most t, and darken the boundary.
    function paintSet(ctx, px) {
      const n = Math.min(px, 600), T = field.T, big = 2 * m.max;
      layer.width = layer.height = n;
      const g = layer.getContext('2d'), img = g.createImageData(n, n), inside = new Uint8Array(n * n);
      const at = (i, j) => Math.min(big, T[j * N + i]);
      for (let v = 0; v < n; v++) {
        const y = Math.max(0, Math.min(N - 1, (n - 0.5 - v) * N / n - 0.5)), j = Math.min(N - 2, y | 0), b = y - j;
        for (let u = 0; u < n; u++) {
          const x = Math.max(0, Math.min(N - 1, (u + 0.5) * N / n - 0.5)), i = Math.min(N - 2, x | 0), a = x - i;
          const c = (1 - b) * ((1 - a) * at(i, j) + a * at(i + 1, j)) + b * ((1 - a) * at(i, j + 1) + a * at(i + 1, j + 1));
          inside[v * n + u] = t > 0 && c <= t ? 1 : 0;
        }
      }
      for (let v = 0; v < n; v++) {
        for (let u = 0; u < n; u++) {
          const p = v * n + u;
          if (!inside[p]) continue;
          const edge = u < 2 || v < 2 || u > n - 3 || v > n - 3 ? false
            : !(inside[p - 2] && inside[p + 2] && inside[p - 2 * n] && inside[p + 2 * n]);
          img.data.set(edge ? [11, 83, 148, 255] : [11, 83, 148, 55], 4 * p);
        }
      }
      g.putImageData(img, 0, 0);
      ctx.drawImage(layer, 0, 0, px, px);
    }

    function frame(now) {
      if (!playing || !visible) return;
      if (field) {
        t += Math.min(0.1, (now - last) / 1000) * m.max / 6;   // one sweep in six seconds
        if (t > m.max) t = 0;
        time.input.value = t;
        time.val.textContent = (+time.input.value).toFixed(2);
        draw();
      }
      last = now;
      requestAnimationFrame(frame);
    }
    const resume = () => requestAnimationFrame(now => { last = now; frame(now); });
    button.addEventListener('click', () => {
      playing = !playing;
      button.textContent = playing ? 'Pause' : 'Play';
      if (playing) resume();
    });
    new IntersectionObserver(entries => {
      visible = entries[entries.length - 1].isIntersecting;
      if (!visible) return;
      if (!started) compute();
      if (playing) resume();
    }).observe(root);
    window.addEventListener('resize', draw);
  }

  if (typeof document !== 'undefined') document.querySelectorAll('.reach-embed').forEach(mount);
  return { MODELS, N };
})();

if (typeof module !== 'undefined') module.exports = ReachEmbed;
