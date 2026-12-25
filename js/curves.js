// Animated gallery of plane curves. Each curve is sampled at the same number of
// points, so that one curve can be morphed into the next point by point.
(function () {
  const N = 900, TAU = 2 * Math.PI, $ = id => document.getElementById(id);
  const sample = f => Array.from({ length: N }, (_, i) => f(i / (N - 1)));
  const euler = () => {
    const L = 5, p = [[0, 0]];
    for (let i = 1; i < N; i++) {
      const s = -L + 2 * L * (i - 0.5) / (N - 1), h = 2 * L / (N - 1), a = Math.PI * s * s / 2;
      p.push([p[i - 1][0] + h * Math.cos(a), p[i - 1][1] + h * Math.sin(a)]);
    }
    return p;
  };
  // Heading and position of a planar path from arcs (curvature 1) and a line.
  const planar = () => {
    const seg = [[1, 2.4], [0, 3], [-1, 2.4]], L = seg.reduce((s, q) => s + q[1], 0), h = L / (N - 1);
    let x = 0, y = 0, th = 0;
    return sample(u => {
      let s = u * L, k = 0;
      for (const [c, l] of seg) { k = c; if (s <= l) break; s -= l; }
      const p = [x, y];
      th += k * h; x += h * Math.cos(th); y += h * Math.sin(th);
      return p;
    });
  };
  // Turn, great-circle arc, and turn on the unit sphere, seen from above the equator.
  const spherical = () => {
    const seg = [[1.8, 1.6], [0, 1.4], [-1.8, 1.6]], L = seg.reduce((s, q) => s + q[1], 0), h = L / (N - 1);
    let X = [0, -0.5, 0.866], T = [1, 0, 0];
    const unit = v => { const n = Math.hypot(...v); return v.map(a => a / n); };
    return sample(u => {
      let s = u * L, k = 0;
      for (const [c, l] of seg) { k = c; if (s <= l) break; s -= l; }
      const p = [X[0], 0.866 * X[2] - 0.5 * X[1]];
      const n = [X[1] * T[2] - X[2] * T[1], X[2] * T[0] - X[0] * T[2], X[0] * T[1] - X[1] * T[0]];
      const next = unit(X.map((a, i) => a + h * T[i]));
      T = unit(T.map((a, i) => a + h * (-X[i] + k * n[i])));
      X = next;
      return p;
    });
  };

  const CURVES = [
    { name: 'Circles and straight lines', eq: 'curvature \\(\\kappa = \\pm 1/r\\) or \\(\\kappa = 0\\)', pts: planar(),
      notes: ['Dubins showed that the shortest forward path with bounded curvature consists of circular arcs of the minimum radius \\(r\\) and straight segments.'] },
    { name: 'Trochoid', eq: '\\(x = w t + r \\sin t, \\quad y = r (1 - \\cos t)\\)', roll: 1,
      pts: sample(u => { const t = u * 3 * TAU; return [0.45 * t + Math.sin(t), 1 - Math.cos(t), 0.45 * t, 1]; }),
      notes: ['In a steady, uniform wind, a turn at constant rate is a trochoid in the ground frame.', 'Techy and Woolsey used this property to compute minimum-time paths. McGee, Spry, and Hedrick treated the same problem as interception of a moving target in the air frame.'] },
    { name: 'Euler spiral (clothoid)', eq: '\\(\\kappa(s) = c\\,s\\)', pts: euler(),
      notes: ['The curvature of a Dubins path jumps between segments, which a vehicle with a finite steering rate cannot follow exactly.', 'Fraichard and Scheuer inserted clothoid arcs to make the curvature continuous. Bertolazzi and Frego computed a single clothoid that joins two positions and headings.'] },
    { name: 'Fermat spiral', eq: '\\(\\rho = \\pm a \\sqrt{\\theta}\\)', pts: sample(u => { const v = 2 * u - 1, t = Math.abs(v) * 3 * Math.PI, p = Math.sign(v) * Math.sqrt(t); return [p * Math.cos(t), p * Math.sin(t)]; }),
      notes: ['The curvature of the spiral is zero at the origin, so it joins a straight segment without a jump.', 'Lekkas et al. used Fermat spirals to make paths curvature continuous.'] },
    { name: 'Helix', eq: '\\(x = r \\cos t, \\quad y = r \\sin t, \\quad z = c\\,t\\)', pts: sample(u => { const t = u * 4 * TAU; return [Math.cos(t), 0.3 * Math.sin(t) + 0.11 * t]; }),
      notes: ['In three dimensions, full turns of a helix add the path length needed to gain or lose altitude.', 'Examples are the Dubins airplane paths of Owen, Beard, and McLain and of Chitsaz and LaValle.'] },
    { name: 'Circles on a sphere', eq: 'small circles and great circles', pts: spherical(), sphere: true,
      notes: ['On a sphere, the turns are arcs of small circles and the straight segments are arcs of great circles (Darbha et al.).'] },
  ];
  // center each curve and scale it into the square [-1, 1]
  CURVES.forEach(c => {
    if (c.sphere) return;
    const xs = c.pts.map(p => p[0]), ys = c.pts.map(p => p[1]);
    const cx = (Math.min(...xs) + Math.max(...xs)) / 2, cy = (Math.min(...ys) + Math.max(...ys)) / 2;
    const k = 1 / Math.max(...c.pts.map(p => Math.max(Math.abs(p[0] - cx), Math.abs(p[1] - cy))), 1e-9);
    c.k = k;
    c.pts = c.pts.map(p => [(p[0] - cx) * k, (p[1] - cy) * k].concat(p.length > 2 ? [(p[2] - cx) * k, (p[3] - cy) * k] : []));
  });

  const canvas = $('curve-canvas'), ctx = canvas.getContext('2d'), select = $('curve-select');
  const MORPH = 2, DRAW = 5, HOLD = 4;
  let index = 0, from = CURVES[0], t = MORPH, last = null, playing = true;
  CURVES.sort((a, b) => a.name.localeCompare(b.name));
  from = CURVES[0];
  CURVES.forEach((c, i) => select.append(new Option(c.name, i)));

  function go(i) {
    from = CURVES[index];
    index = (i + CURVES.length) % CURVES.length;
    select.value = index;
    t = 0;
    const c = CURVES[index];
    $('curve-labels').replaceChildren(...[c.name, c.eq, ...c.notes].map((text, j) => {
      const p = document.createElement('p');
      p.textContent = text;
      p.className = 'curve-label' + (j === 0 ? ' title' : j === 1 ? ' eq' : '');
      p.style.animationDelay = (MORPH + 1.3 * j) + 's';
      return p;
    }));
  }
  function line(pts, n, color, width) {
    ctx.beginPath();
    for (let i = 0; i < n; i++) ctx.lineTo(pts[i][0], -pts[i][1]);
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.stroke();
  }
  function frame(now) {
    if (last !== null && playing) t += Math.min((now - last) / 1000, 0.1);
    last = now;
    const size = canvas.clientWidth, d = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(size * d)) canvas.width = canvas.height = Math.round(size * d);
    const s = canvas.width / 2.4, px = 1 / s;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.fillStyle = '#0e1020';
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.setTransform(s, 0, 0, s, canvas.width / 2, canvas.height / 2);
    const c = CURVES[index], hue = (index * 47 + now / 120) % 360, color = `hsl(${hue}, 85%, 66%)`;
    if (c.sphere && t >= MORPH) {
      ctx.strokeStyle = 'rgba(255,255,255,0.35)';
      ctx.lineWidth = d * px;
      ctx.beginPath(); ctx.arc(0, 0, 1, 0, TAU); ctx.stroke();
    }
    ctx.shadowColor = color;
    ctx.shadowBlur = 14 * d;
    if (t < MORPH) {
      const u = t / MORPH, e = u * u * (3 - 2 * u);
      line(c.pts.map((p, i) => [(1 - e) * from.pts[i][0] + e * p[0], (1 - e) * from.pts[i][1] + e * p[1]]), N, color, 2.4 * d * px);
    } else {
      const u = Math.min((t - MORPH) / DRAW, 1), n = Math.max(2, Math.round(u * N));
      line(c.pts, N, 'rgba(255,255,255,0.14)', 1.2 * d * px);
      line(c.pts, n, color, 2.6 * d * px);
      const p = c.pts[n - 1];
      if (c.roll && u < 1) {  // rolling circle and pen arm
        const r = c.k;
        ctx.shadowBlur = 0;
        ctx.strokeStyle = 'rgba(255,255,255,0.55)';
        ctx.lineWidth = d * px;
        ctx.beginPath(); ctx.arc(p[2], -p[3], r, 0, TAU); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(p[2], -p[3]); ctx.lineTo(p[0], -p[1]); ctx.stroke();
      }
      ctx.fillStyle = '#fff';
      ctx.beginPath(); ctx.arc(p[0], -p[1], 4 * d * px, 0, TAU); ctx.fill();
    }
    if (t > MORPH + DRAW + HOLD) go(index + 1);
    requestAnimationFrame(frame);
  }
  $('curve-prev').addEventListener('click', () => go(index - 1));
  $('curve-next').addEventListener('click', () => go(index + 1));
  $('curve-play').addEventListener('click', e => { playing = !playing; e.target.textContent = playing ? 'Pause' : 'Play'; });
  select.addEventListener('change', () => go(+select.value));
  go(0);
  requestAnimationFrame(frame);
})();
