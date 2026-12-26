// Selection of the shortest path of bounded curvature from a pose to a point
// (final heading free), chosen from the position of the point relative to the
// two turning circles at the start. No DOM access.
//
// Method: M. Tian, Y. Shi, R. Li, and E. Tlelo-Cuautle, "Rapid generation of
// the shortest generalized Dubins path in forced landing," Int. J. Appl. Math.
// Comput. Sci., 35(2):195-207, 2025, doi:10.61822/amcs-2025-0014. The formulas
// are rewritten here for counterclockwise angles. Cite the authors, not this file.

const ForcedLanding = (() => {
  const TAU = 2 * Math.PI;
  // Wrap into [0, 2 pi), with values near 2 pi set to zero.
  const mod = (a) => {
    const m = ((a % TAU) + TAU) % TAU;
    return m > TAU - 1e-9 ? 0 : m;
  };

  // Target in the frame of the start pose (x ahead, y to the left).
  function local(start, q) {
    const dx = q.x - start.x, dy = q.y - start.y, c = Math.cos(start.th), s = Math.sin(start.th);
    return { x: c * dx + s * dy, y: -s * dx + c * dy };
  }

  // Word only. The left side is the mirror image of the right side.
  function word(x, y, r) {
    const right = y <= 0;
    const inside = Math.hypot(x, Math.abs(y) - r) < r;
    if (right) return inside ? 'LR' : 'RS';
    return inside ? 'RL' : 'LS';
  }

  // {word, length, segments: [[letter, length]], heading (final), dL, dR}
  function solve(start, q, r) {
    const { x, y } = local(start, q);
    const w = word(x, y, r);
    const dL = Math.hypot(x, y - r), dR = Math.hypot(x, y + r);
    // Mirror targets on the left so that the point is on the right side.
    const Y = -Math.abs(y), flip = y > 0;
    let segments, turn;
    if (w === 'RS' || w === 'LS') {
      const d = Math.hypot(x, Y + r);
      const s = Math.sqrt(Math.max(d * d - r * r, 0));
      const h = Math.atan2(Y + r, x) - Math.asin(Math.min(1, r / d));
      const t = mod(-h);
      segments = [['R', r * t], ['S', s]];
      turn = -t;
    } else {
      // First circle is the left one, with center (0, r).
      const d = Math.hypot(x, Y - r);
      const chi1 = Math.atan2(Y - r, x);
      const chi2 = Math.acos(Math.max(-1, Math.min(1, (3 * r * r + d * d) / (4 * r * d))));
      // Of the two second circles, the one with the shorter first arc.
      const [ts, center] = [chi1 + chi2, chi1 - chi2]
        .map((chi) => [mod(chi + Math.PI / 2), { x: 2 * r * Math.cos(chi), y: r + 2 * r * Math.sin(chi) }])
        .sort((a, b) => a[0] - b[0])[0];
      const te = mod(Math.atan2(r - center.y, -center.x) - Math.atan2(Y - center.y, x - center.x));
      segments = [['L', r * ts], ['R', r * te]];
      turn = ts - te;
    }
    if (flip) {
      const other = { L: 'R', R: 'L', S: 'S' };
      segments = segments.map(([k, v]) => [other[k], v]);
      turn = -turn;
    }
    return { word: w, length: segments[0][1] + segments[1][1], segments, heading: mod(start.th + turn), dL, dR };
  }

  return { mod, local, word, solve };
})();
