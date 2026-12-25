// Minimum time for a Dubins car to leave a convex polygon, following
// Weintraub, Von Moll, Casbeer, Manyam, Pachter, Taylor, and Chapman
// (arXiv:2410.01589). Each edge line has a closed-form solution (turn toward
// the outward normal, then go straight), and the smallest time over the edges
// is selected. The speed is one. Written for dubinspaths.com.

(function () {
  const root = typeof window !== 'undefined' ? window : globalThis;
  const PI = Math.PI, TWO_PI = 2 * PI;
  const wrap = a => a - TWO_PI * Math.ceil((a - PI) / TWO_PI);   // (-pi, pi]

  // Vertices [{x, y}] in counterclockwise order.
  const isConvex = poly => poly.every((a, i) => {
    const b = poly[(i + 1) % poly.length], c = poly[(i + 2) % poly.length];
    return (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x) > 1e-9;
  });

  // Outward unit normal of edge i and the distance from p to its line.
  function edge(poly, i, p) {
    const a = poly[i], b = poly[(i + 1) % poly.length];
    const len = Math.hypot(b.x - a.x, b.y - a.y);
    const nx = (b.y - a.y) / len, ny = -(b.x - a.x) / len;
    return { a, b, normal: Math.atan2(ny, nx), d: nx * (a.x - p.x) + ny * (a.y - p.y) };
  }

  const inside = (poly, p) => poly.every((_, i) => edge(poly, i, p).d > 0);

  // Minimum time from the distance d to a line, with the heading theta measured
  // from the normal of the line, and turn radius R.
  function toLine(d, theta, R) {
    const th = Math.abs(theta), s = R * Math.sin(th);
    const turnOnly = th > 0 && s >= d;
    const final = turnOnly ? Math.asin(Math.min(1, (s - d) / R)) : 0;
    const arc = th - final, straight = turnOnly ? 0 : d - s;
    return {
      time: R * arc + straight, arc, straight, final,
      dir: theta > 0 ? 'R' : 'L',
      type: th < 1e-9 ? 'straight' : turnOnly ? 'turn' : 'turn-straight'
    };
  }

  // p: {x, y, th} inside the polygon. Returns one entry per edge, in order.
  function solve(poly, p, R) {
    return poly.map((_, i) => {
      const e = edge(poly, i, p), sol = toLine(e.d, wrap(p.th - e.normal), R);
      return { edge: i, ...sol, word: sol.dir + 'S' + sol.dir, tpq: [sol.arc, sol.straight / R, 0] };
    });
  }

  const best = sols => sols.reduce((a, b) => (b.time < a.time ? b : a));

  root.PolygonExit = { isConvex, inside, edge, toLine, solve, best };
})();
