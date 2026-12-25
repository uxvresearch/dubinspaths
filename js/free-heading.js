// Shortest forward path with bounded curvature from a pose to a point when the
// final heading is free. No DOM access.
//
// Candidate types (LS, RS, LR, RL): X.-N. Bui, P. Soueres, J.-D. Boissonnat,
// and J.-P. Laumond, "Shortest path synthesis for Dubins non-holonomic robot,"
// IEEE ICRA, 1994. Written for dubinspaths.com.

const FreeHeading = (() => {
  const TAU = 2 * Math.PI;
  // Wrap into [0, 2 pi), with values near 2 pi set to zero.
  const mod = (a) => {
    const m = ((a % TAU) + TAU) % TAU;
    return m > TAU - 1e-9 ? 0 : m;
  };

  // All candidates from the pose start to the point p, shortest first, as
  // {word, length, segments: [[letter, length]], heading} (final heading).
  function candidates(start, p, r) {
    const out = [];
    for (const [d, first, other] of [[1, 'L', 'R'], [-1, 'R', 'L']]) {
      const cx = start.x - d * r * Math.sin(start.th), cy = start.y + d * r * Math.cos(start.th);
      const D = Math.hypot(p.x - cx, p.y - cy), ang = Math.atan2(p.y - cy, p.x - cx);

      // Turn, then a straight line along the tangent through the point.
      if (D >= r - 1e-12) {
        const s = Math.sqrt(Math.max(D * D - r * r, 0));
        const th = ang + d * Math.atan2(r, s);
        const t = mod(d * (th - start.th));
        out.push({ word: first + 'S', length: r * t + s, segments: [[first, r * t], ['S', s]], heading: mod(th) });
      }

      // Two turns. The second circle touches the first and passes through
      // the point, so its center is at distance 2r and r from the two.
      if (D >= r - 1e-12 && D <= 3 * r + 1e-12) {
        const a = (3 * r * r + D * D) / (2 * D);
        const h = Math.sqrt(Math.max(4 * r * r - a * a, 0));
        const ex = Math.cos(ang), ey = Math.sin(ang);
        for (const side of [1, -1]) {
          const c2x = cx + a * ex - side * h * ey, c2y = cy + a * ey + side * h * ex;
          const mx = 0.5 * (cx + c2x), my = 0.5 * (cy + c2y);
          const th = Math.atan2(my - cy, mx - cx) + d * Math.PI / 2;
          const t = mod(d * (th - start.th));
          const u = mod(-d * (Math.atan2(p.y - c2y, p.x - c2x) - Math.atan2(my - c2y, mx - c2x)));
          out.push({ word: first + other, length: r * (t + u), segments: [[first, r * t], [other, r * u]], heading: mod(th - d * u) });
        }
      }
    }
    return out.sort((a, b) => a.length - b.length);
  }

  // Polyline of {x, y, th} along the segments, roughly step apart.
  function sample(start, segments, r, step = 0.04) {
    let { x, y, th } = start;
    const pts = [{ x, y, th }];
    for (const [letter, length] of segments) {
      const d = letter === 'L' ? 1 : letter === 'R' ? -1 : 0;
      const n = Math.max(1, Math.ceil(length / step)), ds = length / n;
      for (let i = 0; i < n; i++) {
        if (!d) {
          x += ds * Math.cos(th);
          y += ds * Math.sin(th);
        } else {
          const next = th + d * ds / r;
          x += d * r * (Math.sin(next) - Math.sin(th));
          y -= d * r * (Math.cos(next) - Math.cos(th));
          th = next;
        }
        pts.push({ x, y, th });
      }
    }
    return pts;
  }

  return { mod, candidates, sample };
})();
