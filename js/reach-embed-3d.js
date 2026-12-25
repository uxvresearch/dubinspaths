// Reachable sets for the 3D planner pages of dubinspaths.com. Mounts into
// <div class="reach-3d" data-model="..."> and reads the model parameters from
// the sliders of the page. The start is at the origin with heading along +x,
// the final heading is free, and each set is found by sampling paths forward.
// The computation starts when the placeholder scrolls into view.

const ReachEmbed3D = (() => {
  const TAU = 2 * Math.PI, DEG = Math.PI / 180;

  // Positions of a planar vehicle against path cost. Lengths are in units of
  // the left turn radius. The right turn radius is rR, and a turn of length l
  // costs wL * l or wR * l (a straight segment costs its length).
  // table.pre[cell * (nb + 1) + b] counts the occupied cost bins below b.
  function planarTable(o) {
    const rR = o.rR || 1, wL = o.wL || 1, wR = o.wR || 1, C = o.cmax;
    const N = o.N || 161, nb = o.nb || 64, dc = C / nb, cell = 2 * C / (N - 1);
    const occ = new Uint8Array(N * N * nb);
    const radius = { L: 1, R: -rR, S: 0 }, weight = { L: wL, R: wR, S: 1 };

    // Pose after a length l of the given segment type.
    const go = (p, c, l) => {
      const r = radius[c];
      if (!r) return { x: p.x + l * Math.cos(p.th), y: p.y + l * Math.sin(p.th), th: p.th };
      const th = p.th + l / r;
      return { x: p.x + r * (Math.sin(th) - Math.sin(p.th)), y: p.y - r * (Math.cos(th) - Math.cos(p.th)), th };
    };

    const da = o.da || 0.025, inv = 1 / cell;
    for (const word of ['LSL', 'LSR', 'RSL', 'RSR', 'LRL', 'RLR']) {
      const [c1, c2, c3] = word;
      const r1 = Math.abs(radius[c1]), w1 = weight[c1], w2 = weight[c2], w3 = weight[c3];
      const straight = c2 === 'S';
      const max2 = straight ? C : TAU * Math.abs(radius[c2]);
      const step2 = straight ? dc : 0.1;
      for (let a = 0; a < TAU; a += da) {
        const k1 = a * r1 * w1;
        if (k1 > C) break;
        const p1 = go({ x: 0, y: 0, th: 0 }, c1, a * r1);
        for (let l2 = 0; l2 <= max2; l2 += step2) {
          const k2 = k1 + l2 * w2;
          if (k2 > C) break;
          const p2 = go(p1, c2, l2);
          // Points on the third segment, by repeated rotation about its center.
          const r3 = radius[c3], end = Math.min(TAU * Math.abs(r3), (C - k2) / w3), dl = dc / (2 * w3);
          const cx = p2.x - r3 * Math.sin(p2.th), cy = p2.y + r3 * Math.cos(p2.th);
          const cd = Math.cos(dl / r3), sd = Math.sin(dl / r3);
          let u = p2.x - cx, v = p2.y - cy;
          for (let n = 0, m = Math.floor(end / dl); n <= m; n++) {
            const i = ((u + cx + C) * inv + 0.5) | 0, j = ((v + cy + C) * inv + 0.5) | 0;
            const bin = ((k2 + n * dl * w3) / dc) | 0;
            if (i >= 0 && i < N && j >= 0 && j < N && bin < nb) occ[(j * N + i) * nb + bin] = 1;
            const t = u * cd - v * sd;
            v = u * sd + v * cd;
            u = t;
          }
        }
      }
    }

    // A full circle of radius at least the minimum at the start adds any cost
    // of one minimum circle or more and does not move the end of the path.
    const loop = Math.ceil(Math.min(TAU * wL, TAU * rR * wR) / dc);
    const pre = new Uint16Array(N * N * (nb + 1));
    for (let q = 0; q < N * N; q++) {
      let first = nb, sum = 0;
      for (let b = 0; b < nb; b++) {
        if (occ[q * nb + b] && first === nb) first = b;
        sum += occ[q * nb + b] || b >= first + loop ? 1 : 0;
        pre[q * (nb + 1) + b + 1] = sum;
      }
    }
    return { pre, N, nb, dc, C, cell };
  }

  // Is (x, y), in table units, the end of a path with cost in [c0, c1]?
  function occupied(t, x, y, c0, c1) {
    const i = Math.round((x + t.C) / t.cell), j = Math.round((y + t.C) / t.cell);
    if (i < 0 || i >= t.N || j < 0 || j >= t.N || c1 < c0) return false;
    const a = Math.max(0, Math.min(t.nb - 1, Math.floor(c0 / t.dc)));
    const b = Math.max(0, Math.min(t.nb - 1, Math.floor(c1 / t.dc)));
    const k = (j * t.N + i) * (t.nb + 1);
    return t.pre[k + b + 1] > t.pre[k + a];
  }

  // Length of a vertical turn and straight segment from level flight to the
  // point (s, z), z >= 0, or null if the pitch limit g or the radius rv do not
  // allow it.
  function verticalLength(s, z, rv, g) {
    if (z < 1e-12) return s;
    const q2 = s * s + z * z - 2 * z * rv;
    if (q2 < 0) return null;
    const q = Math.sqrt(q2), a = Math.atan2(z - rv, s) + Math.atan2(rv, q);
    return a >= 0 && a <= g + 1e-9 ? rv * a + q : null;
  }

  // Horizontal radius multipliers sampled for the decoupled 3D models.
  const MULTIPLIERS = [1.02, 1.1, 1.25, 1.5, 2, 3, 5];

  // Cost intervals [radius multiplier, c0, c1] that reach altitude z (in units
  // of the turn radius) within the path length T.
  function intervals(model, v, z, T) {
    const h = Math.abs(z);
    if (model === 'chitsaz') return [[1, h / v.climb, T]];
    if (model === 'airplane') {
      return h < T ? [[1, h / Math.tan(v.gmax * DEG), Math.sqrt(T * T - h * h)]] : [];
    }
    // Decoupled horizontal and vertical paths.
    const g = (z < 0 ? v.gmin : v.gmax) * DEG;
    const out = h < 1e-9 ? [[1, 0, T]] : [];
    for (const m of MULTIPLIERS) {
      const rv = 1 / Math.sqrt(1 - 1 / (m * m));
      let s0 = null, s1 = null;
      for (let s = 0; s <= T + 1e-9; s += T / 100) {
        const l = verticalLength(s, h, rv, g);
        if (l !== null && l <= T) { if (s0 === null) s0 = s; s1 = s; }
      }
      if (s0 !== null) out.push([m, s0, s1]);
    }
    return out;
  }

  // Largest altitude change within the path length T, in turn radii.
  function altitudeLimit(model, v, T, up) {
    if (model === 'chitsaz') return v.climb * T;
    if (model === 'airplane') return T * Math.sin(v.gmax * DEG);
    const g = (up ? v.gmax : v.gmin) * DEG, rv = 1 / Math.sqrt(1 - 1 / 25);
    if (T <= rv * g) return rv * (1 - Math.cos(T / rv));
    return rv * (1 - Math.cos(g)) + (T - rv * g) * Math.sin(g);
  }

  // Shortest path length to each latitude and longitude cell of the unit
  // sphere, for turns of radius r. Uses DubinsSphere from dubins-sphere.js.
  function sphereTable(r) {
    const S = DubinsSphere, NLAT = 90, NLON = 180, far = 4 * Math.PI;
    const T = new Float32Array(NLAT * NLON).fill(Infinity);
    const step = 0.03, R0 = S.frame(0, 0, 0);
    // Turn angle (arc length for G) of each letter per unit of path length.
    const rate = l => l === 'G' ? 1 : 1 / r;
    // Position on each segment type, in the frame at the start of the segment.
    const ahead = {};
    for (const [letter, total] of [['L', TAU * r], ['R', TAU * r], ['G', TAU]]) {
      ahead[letter] = [];
      for (let k = 0; k <= Math.ceil(total / step); k++) {
        const M = S.rot(S.axis(letter, r), k * step * rate(letter));
        ahead[letter].push([M[0][0], M[1][0], M[2][0]]);
      }
    }
    // Mark the points of one segment that starts at R after a length len.
    function walk(R, len, letter) {
      const a = R[0], b = R[1], c = R[2];
      let s = len;
      for (const v of ahead[letter]) {
        if (s >= far) break;
        const x = a[0] * v[0] + a[1] * v[1] + a[2] * v[2];
        const y = b[0] * v[0] + b[1] * v[1] + b[2] * v[2];
        const z = c[0] * v[0] + c[1] * v[1] + c[2] * v[2];
        const i = Math.min(NLAT - 1, ((Math.asin(Math.max(-1, Math.min(1, z))) / Math.PI + 0.5) * NLAT) | 0);
        const j = Math.min(NLON - 1, ((Math.atan2(y, x) / TAU + 0.5) * NLON) | 0);
        if (s < T[i * NLON + j]) T[i * NLON + j] = s;
        s += step;
      }
    }
    const da = 0.07;   // turn angle between sampled switching points
    for (const [first, other] of [['L', 'R'], ['R', 'L']]) {
      const D1 = S.rot(S.axis(first, r), da), D2 = S.rot(S.axis(other, r), da);
      let R1 = R0;
      for (let a = 0; a < TAU; a += da) {
        walk(R1, a * r, other);        // second arc of a CC path
        let R2 = R1;
        for (let b = 0; b < TAU; b += da) {
          walk(R2, (a + b) * r, first);   // third arc of a CCC path
          R2 = S.mul(R2, D2);
        }
        R1 = S.mul(R1, D1);
      }
    }
    // Turn then great circle, with a finer spacing of switching points.
    for (const first of ['L', 'R']) {
      const D = S.rot(S.axis(first, r), 0.02);
      let R1 = R0;
      for (let a = 0; a < TAU; a += 0.02) { walk(R1, a * r, 'G'); R1 = S.mul(R1, D); }
    }
    return { T, NLAT, NLON };
  }

  // ---- page interface ----

  const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
  const el = id => document.getElementById(id);
  const num = (id, fallback) => el(id) ? parseFloat(el(id).value) : fallback;

  const PARAMS = {
    airplane: () => ({ r: num('r', 1), gmax: num('gmax', 15) }),
    chitsaz: () => ({ r: num('r', 1), climb: num('climb', 0.3) }),
    curvature: () => ({ r: num('r', 1), gmin: Math.abs(num('gmin', -15)), gmax: num('gmax', 20) }),
    vanaowen: () => { const g = num('gmax', 30); return { r: num('rho', 1), gmin: g, gmax: g }; },
    gliding: () => ({ h: num('h', 250), E: num('e', 10), rl: num('rl', 150), rr: num('rr', 150),
                      kl: num('kl', 0.87), kr: num('kr', 0.87) }),
    sphere: () => ({ r: num('radius', 0.4) }),
  };

  function mount(box) {
    const model = box.dataset.model, sphere = model === 'sphere', glide = model === 'gliding';
    const name = glide ? 'Altitude lost' : sphere ? 'Path length T'
      : model === 'chitsaz' ? 'Travel time T (times V)' : 'Path length T';   // plain text, for aria-label
    const what = name.replace(/\b[TV]\b/g, '\\($&\\)');
    box.innerHTML = `<div class="viz-wrap"><div class="viz-layout">
      <div style="min-width:0"><canvas style="width:100%; aspect-ratio:1; touch-action:none;" aria-label="Reachable set"></canvas></div>
      <div class="controls">
        ${sphere ? '' : `<div class="btn-row"><button class="btn secondary" data-v="3d">3D</button>
          <button class="btn secondary" data-v="slice">Altitude slice</button></div>`}
        <div class="control"><label><span>${what}</span> <span class="val" data-o="t"></span></label>
          <input type="range" data-i="t" min="0.02" max="1" step="0.01" value="0.5" aria-label="${name}"></div>
        ${sphere || glide ? '' : `<div class="control"><label><span>Slice altitude</span> <span class="val" data-o="z"></span></label>
          <input type="range" data-i="z" min="-1" max="1" step="0.05" value="0" aria-label="Slice altitude"></div>`}
        <div class="btn-row"><button class="btn" data-play>Play</button></div>
        <div class="hint" data-o="msg">Computing...</div>
      </div></div></div>`;
    const canvas = box.querySelector('canvas'), ctx = canvas.getContext('2d');
    const q = s => box.querySelector(s);
    const tIn = q('[data-i=t]'), zIn = q('[data-i=z]');
    let view = sphere ? 'sphere' : '3d', az = sphere ? 0.5 : -0.6, elev = sphere ? 0.35 : 0.5;
    let table = null, key = '', playing = null, pending = null, drag = null, w = 0;

    // Parameters that change the sampled table. The other parameters only
    // change how the table is read.
    const tableKey = v => sphere ? v.r : glide ? [v.rl, v.rr, v.kl, v.kr, cmax(v)].join() : 'unit';
    const cmax = v => Math.min(40, v.E * v.h / v.rl);

    function compute() {
      const v = PARAMS[model](), k = String(tableKey(v));
      if (k !== key) {
        key = k;
        table = sphere ? sphereTable(v.r)
          : glide ? planarTable({ rR: v.rr / v.rl, wL: 1 / v.kl, wR: 1 / v.kr, cmax: cmax(v), nb: 100,
                                  da: cmax(v) > 20 ? 0.015 : 0.025 })
          : planarTable({ cmax: 3 * Math.PI, nb: 64 });
      }
      draw();
    }
    // Delay so that the message is painted and a moving slider is not blocked.
    function schedule(ms) {
      clearTimeout(pending);
      pending = setTimeout(compute, ms);
    }

    function setup() {
      w = canvas.getBoundingClientRect().width;
      const d = window.devicePixelRatio || 1;
      canvas.width = canvas.height = w * d;
      ctx.setTransform(d, 0, 0, d, 0, 0);
      ctx.font = '15px serif';
    }

    function drawSphere() {
      const t = +tIn.value * TAU, k = 0.46 * w;
      const ca = Math.cos(az), sa = Math.sin(az), ce = Math.cos(elev), se = Math.sin(elev);
      const project = (lat, lon) => {
        const x = Math.cos(lat) * Math.cos(lon), y = Math.cos(lat) * Math.sin(lon), z = Math.sin(lat);
        const depth = ca * x + sa * y;
        return [w / 2 + k * (-sa * x + ca * y), w / 2 - k * (ce * z - se * depth), ce * depth + se * z];
      };
      const { T, NLAT, NLON } = table;
      ctx.strokeStyle = '#999'; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.arc(w / 2, w / 2, k, 0, TAU); ctx.stroke();
      ctx.fillStyle = css('--accent2');
      let reached = 0, total = 0;
      for (let i = 0; i < NLAT; i++) {
        const a = (i / NLAT - 0.5) * Math.PI, b = a + Math.PI / NLAT, area = Math.cos(a + Math.PI / NLAT / 2);
        for (let j = 0; j < NLON; j++) {
          total += area;
          const len = T[i * NLON + j];
          if (len > t) continue;
          reached += area;
          const c = (j / NLON - 0.5) * TAU, d = c + TAU / NLON;
          const p = [project(a, c), project(a, d), project(b, d), project(b, c)];
          if (p[0][2] < 0) continue;
          ctx.globalAlpha = 0.85 - 0.55 * len / t;
          ctx.beginPath();
          p.forEach((s, n) => n ? ctx.lineTo(s[0], s[1]) : ctx.moveTo(s[0], s[1]));
          ctx.fill();
        }
      }
      ctx.globalAlpha = 1;
      const s = project(0, 0), e = project(0, 0.15);
      if (s[2] >= 0) {
        ctx.strokeStyle = ctx.fillStyle = css('--accent'); ctx.lineWidth = 3;
        ctx.beginPath(); ctx.moveTo(s[0], s[1]); ctx.lineTo(e[0], e[1]); ctx.stroke();
        ctx.beginPath(); ctx.arc(s[0], s[1], 5, 0, TAU); ctx.fill();
        ctx.fillText('start', s[0] + 6, s[1] + 16);
      }
      q('[data-o=t]').textContent = t.toFixed(2);
      q('[data-o=msg]').textContent = 'Turn radius \\(r = ' + PARAMS.sphere().r.toFixed(2) + '\\). Reached: ' +
        (100 * reached / total).toFixed(0) + '% of the sphere. Darker points are reached sooner. Drag to rotate.';
    }

    function drawPlanar() {
      const v = PARAMS[model]();
      const unit = glide ? v.rl : v.r;
      // Extent of the plot and of the altitude slices, in turn radii.
      let T, zlo, zhi, R, inside;
      if (glide) {
        T = +tIn.value * table.C;
        const lost = c => c * unit / v.E;          // altitude lost at cost c
        zlo = -lost(T) / unit; zhi = 0;
        R = table.C;
        inside = (x, y, z) => {
          const c = -z * v.E;
          return occupied(table, x, y, c, c);
        };
        q('[data-o=t]').textContent = lost(T).toFixed(0) + ' of ' + v.h;
      } else {
        T = +tIn.value * 3 * Math.PI;
        zhi = altitudeLimit(model, v, T, true);
        zlo = -altitudeLimit(model, v, T, false);
        R = 3 * Math.PI * 1.02;
        let cacheZ = null, cache = null;
        inside = (x, y, z) => {
          if (z !== cacheZ) { cacheZ = z; cache = intervals(model, v, z, T); }
          return cache.some(([m, c0, c1]) => occupied(table, x / m, y / m, c0 / m, c1 / m));
        };
        q('[data-o=t]').textContent = (T * unit).toFixed(2);
      }
      const G = 121, cell = 2 * R / (G - 1), mask = new Uint8Array(G * G);
      const fill = z => {
        for (let j = 0; j < G; j++)
          for (let i = 0; i < G; i++) mask[j * G + i] = inside(i * cell - R, j * cell - R, z) ? 1 : 0;
      };
      const zs = glide ? zlo : (+zIn.value >= 0 ? +zIn.value * zhi : -+zIn.value * zlo);
      if (!glide) q('[data-o=z]').textContent = (zs * unit).toFixed(2);

      const ca = Math.cos(az), sa = Math.sin(az), ce = Math.cos(elev), se = Math.sin(elev);
      const flat = view === 'slice';
      const scale = 0.47 * w / (flat ? R : R * 1.25);
      // Equal scale on all axes, except that small glide altitudes are enlarged.
      const zx = glide && !flat ? Math.max(1, 0.8 * R / Math.max(-zlo, 1e-9)) : 1;
      const zm = glide ? zlo / 2 : 0;
      const proj = (x, y, z) => flat ? [w / 2 + scale * x, w / 2 - scale * y]
        : [w / 2 + scale * (x * ca - y * sa), w / 2 - scale * ((z - zm) * zx * ce + (x * sa + y * ca) * se)];
      const line = (a, b, color, width) => {
        ctx.strokeStyle = color; ctx.lineWidth = width;
        ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
      };
      const s = Math.max(2, scale * cell);
      const dots = (z, color, size, filled) => {
        fill(z);
        ctx.fillStyle = color;
        for (let j = 1; j < G - 1; j++) {
          for (let i = 1; i < G - 1; i++) {
            const k = j * G + i;
            if (!mask[k]) continue;
            const edge = !(mask[k - 1] && mask[k + 1] && mask[k - G] && mask[k + G]);
            if (!edge && !filled) continue;
            const p = proj(i * cell - R, j * cell - R, z), d = edge || flat ? size : size / 2;
            ctx.fillRect(p[0] - d / 2, p[1] - d / 2, d, d);
          }
        }
      };

      if (flat) {
        ctx.globalAlpha = 0.6;
        dots(zs, css('--accent2'), s + 0.5, true);
        ctx.globalAlpha = 1;
      } else {
        const levels = 17;
        ctx.globalAlpha = 0.45;
        for (let n = 0; n < levels; n++) dots(zlo + (zhi - zlo) * n / (levels - 1), css('--accent2'), 2, false);
        ctx.globalAlpha = 1;
        dots(zs, css('--accent'), 3, false);
      }

      // Axes, spacing bar, and start with its heading.
      const raw = R / 3, mag = Math.pow(10, Math.floor(Math.log10(raw * unit)));
      const d = mag * (raw * unit / mag < 2 ? 1 : raw * unit / mag < 5 ? 2 : 5);
      const o = proj(0, 0, 0), L = d / unit;
      for (const [name, p] of [['x', proj(L, 0, 0)], ['y', proj(0, L, 0)]].concat(
        flat ? [] : [['z', proj(0, 0, L / zx)]])) {
        line(o, p, css('--ink'), 1.5);
        ctx.fillStyle = css('--ink');
        ctx.fillText(name, p[0] + 4, p[1] - 4);
      }
      ctx.fillStyle = css('--ink');
      ctx.beginPath(); ctx.arc(o[0], o[1], 4, 0, TAU); ctx.fill();
      ctx.fillStyle = css('--ink-faint');
      ctx.fillText('axis length ' + +d.toPrecision(2), 6, w - 8);

      let msg = flat ? 'Top view at the altitude ' : 'Outlines at several altitudes; the orange outline is at altitude ';
      msg += glide ? (v.h + zs * unit).toFixed(0) + ' (start altitude ' + v.h + ').' : (zs * unit).toFixed(2) + '.';
      if (!flat) msg += ' Drag to rotate.';
      if (zx > 1.05) msg += ' The altitude axis is enlarged ' + zx.toFixed(1) + ' times.';
      if (glide && v.E * v.h / v.rl > 40) msg += ' The altitude lost is shown up to ' + (40 * v.rl / v.E).toFixed(0) + '.';
      q('[data-o=msg]').textContent = msg;
    }

    function draw() {
      if (!table) return;
      setup();
      if (sphere) drawSphere(); else drawPlanar();
    }

    function stop() {
      cancelAnimationFrame(playing);
      playing = null;
      q('[data-play]').textContent = 'Play';
    }
    q('[data-play]').addEventListener('click', () => {
      if (playing) { stop(); return; }
      if (+tIn.value >= 1) tIn.value = tIn.min;
      let last = null;
      q('[data-play]').textContent = 'Pause';
      const tick = now => {
        // The full range takes 8 seconds.
        if (last === null || now - last > 60) {
          if (last !== null) tIn.value = Math.min(1, +tIn.value + Math.max(0.01, (now - last) / 8000));
          last = now;
          draw();
        }
        if (+tIn.value < 1) playing = requestAnimationFrame(tick); else stop();
      };
      playing = requestAnimationFrame(tick);
    });
    tIn.addEventListener('input', () => { stop(); draw(); });
    if (zIn) zIn.addEventListener('input', draw);
    box.querySelectorAll('[data-v]').forEach(b => b.addEventListener('click', () => { view = b.dataset.v; draw(); }));
    canvas.addEventListener('pointerdown', e => { drag = [e.clientX, e.clientY]; canvas.setPointerCapture(e.pointerId); });
    canvas.addEventListener('pointermove', e => {
      if (!drag || view === 'slice') return;
      az += (sphere ? -1 : 1) * (e.clientX - drag[0]) * 0.008;
      elev = Math.max(sphere ? -1.5 : 0, Math.min(1.5, elev + (e.clientY - drag[1]) * 0.008));
      drag = [e.clientX, e.clientY];
      draw();
    });
    canvas.addEventListener('pointerup', () => { drag = null; });
    canvas.addEventListener('pointercancel', () => { drag = null; });
    window.addEventListener('resize', draw);
    // Follow the sliders of the planner above.
    const changed = e => { if (table && !box.contains(e.target)) schedule(300); };
    document.addEventListener('input', changed);
    document.addEventListener('click', e => {
      if (e.target.closest('button') && !box.contains(e.target)) changed(e);
    });

    if (!('IntersectionObserver' in window)) { schedule(30); return; }
    const seen = new IntersectionObserver(entries => {
      if (!entries.some(e => e.isIntersecting)) return;
      seen.disconnect();
      schedule(30);
    });
    seen.observe(box);
  }

  if (typeof document !== 'undefined') document.querySelectorAll('.reach-3d').forEach(mount);

  return { planarTable, occupied, intervals, altitudeLimit, verticalLength, sphereTable };
})();
