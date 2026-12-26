// Coverage of a convex field with parallel swaths and headland turns. No DOM
// access. Needs dubins-core.js and reeds-shepp.js.
//
// Method: G. Mier, J. Valente, and S. de Bruin, "Fields2Cover: An open-source
// coverage path planning library for unmanned agricultural vehicles," IEEE
// Robotics and Automation Letters, 2023. Authors' code (please use and cite
// it): https://github.com/Fields2Cover/Fields2Cover
//
// The swath placement, the search over swath angles, and the boustrophedon,
// snake, and spiral orders are unofficial adaptations of the Fields2Cover
// sources (commit 0834ca1), with changes. The authors have not reviewed or
// endorsed this file.
//
// Notice for Fields2Cover (BSD 3-Clause License):
//
// Copyright (c) 2020-2024, Wageningen University
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// * Redistributions of source code must retain the above copyright notice, this
//   list of conditions and the following disclaimer.
//
// * Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.
//
// * Neither the name of the copyright holder nor the names of its
//   contributors may be used to endorse or promote products derived from
//   this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// Polygons are arrays of {x, y} in counterclockwise order.

const FieldCoverage = (() => {
  const DEG = Math.PI / 180;
  const SPIRAL_SIZE = 6;

  const area = (poly) => poly.reduce((s, p, i) => {
    const q = poly[(i + 1) % poly.length];
    return s + p.x * q.y - q.x * p.y;
  }, 0) / 2;

  // True if every turn of the boundary is to the left and the boundary winds once.
  function isConvex(poly) {
    let total = 0;
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length], c = poly[(i + 2) % poly.length];
      const ux = b.x - a.x, uy = b.y - a.y, vx = c.x - b.x, vy = c.y - b.y;
      const cross = ux * vy - uy * vx;
      if (cross <= 1e-9) return false;
      total += Math.atan2(cross, ux * vx + uy * vy);
    }
    return Math.abs(total - 2 * Math.PI) < 1e-6;
  }

  // Part of poly in the half-plane nx*x + ny*y >= c.
  function clip(poly, nx, ny, c) {
    const out = [];
    for (let i = 0; i < poly.length; i++) {
      const p = poly[i], q = poly[(i + 1) % poly.length];
      const dp = nx * p.x + ny * p.y - c, dq = nx * q.x + ny * q.y - c;
      if (dp >= 0) out.push(p);
      if (dp * dq < 0) {
        const t = dp / (dp - dq);
        out.push({ x: p.x + t * (q.x - p.x), y: p.y + t * (q.y - p.y) });
      }
    }
    return out;
  }

  // Field without a headland of constant width h (may be empty).
  function mainland(field, h) {
    let out = field.slice();
    field.forEach((a, i) => {
      const b = field[(i + 1) % field.length];
      const len = Math.hypot(b.x - a.x, b.y - a.y);
      const nx = -(b.y - a.y) / len, ny = (b.x - a.x) / len;
      out = clip(out, nx, ny, nx * a.x + ny * a.y + h);
    });
    return out.length >= 3 && area(out) > 1e-9 ? out : [];
  }

  const rotate = (p, a) => ({
    x: Math.cos(a) * p.x - Math.sin(a) * p.y,
    y: Math.sin(a) * p.x + Math.cos(a) * p.y,
  });

  // Swaths in the frame rotated by -ang, ordered from bottom to top.
  function swathsRotated(poly, w) {
    const ys = poly.map((p) => p.y), y0 = Math.min(...ys), height = Math.max(...ys) - y0;
    const out = [];
    for (let k = 0; k * w < height - 1e-9; k++) {
      const y = y0 + (k + 0.5) * w;
      const xs = [];
      poly.forEach((p, i) => {
        const q = poly[(i + 1) % poly.length];
        if ((p.y - y) * (q.y - y) <= 0 && p.y !== q.y) {
          xs.push(p.x + (y - p.y) / (q.y - p.y) * (q.x - p.x));
        }
      });
      if (xs.length < 2) continue;
      const x0 = Math.min(...xs), x1 = Math.max(...xs);
      if (x1 - x0 > 1e-6) out.push({ x0, x1, y });
    }
    return out;
  }

  // Fraction of the mainland inside the swath rectangles (they do not overlap).
  function coverage(poly, swaths, w) {
    const total = area(poly);
    if (!(total > 0)) return 0;
    let covered = 0;
    for (const s of swaths) {
      let part = clip(poly, 1, 0, s.x0);
      part = clip(part, -1, 0, -s.x1);
      part = clip(part, 0, 1, s.y - w / 2);
      part = clip(part, 0, -1, -(s.y + w / 2));
      if (part.length >= 3) covered += area(part);
    }
    return covered / total;
  }

  const totalLength = (swaths) => swaths.reduce((s, v) => s + v.x1 - v.x0, 0);

  // Value to be minimized at swath angle ang.
  function cost(inner, w, ang, objective) {
    const poly = inner.map((p) => rotate(p, -ang));
    const swaths = swathsRotated(poly, w);
    if (!swaths.length) return Infinity;
    if (objective === 'count') return swaths.length;
    if (objective === 'length') return totalLength(swaths);
    return -coverage(poly, swaths, w);
  }

  // Brute-force search. The first angle with the smallest cost is returned.
  function bestAngle(inner, w, objective, step = DEG) {
    let best = 0, value = Infinity;
    const n = Math.round(2 * Math.PI / step);
    for (let i = 0; i < n; i++) {
      const c = cost(inner, w, i * step, objective);
      if (c < value - 1e-9) { value = c; best = i * step; }
    }
    return best;
  }

  // Visiting order of n swaths numbered from 0 across the field.
  function order(n, pattern) {
    const a = Array.from({ length: n }, (_, i) => i);
    const move = (from, to) => a.splice(to, 0, a.splice(from, 1)[0]);
    if (pattern === 'snake' && n > 2) {
      let i;
      for (i = 1; i < Math.floor((n - 1) / 2) + 1; i++) move(i, n - 1);
      a.push(...a.splice(i + 1).reverse());
      if (n % 2 === 1) move(i, n - 1);
    }
    if (pattern === 'spiral') {
      const spiral = (offset, size) => {
        for (let j = (offset + 1) % 2; j < size; j += 2) move(offset + size - 1, offset + j);
      };
      const full = Math.floor(n / SPIRAL_SIZE);
      for (let i = 0; i < full; i++) spiral(i * SPIRAL_SIZE, SPIRAL_SIZE);
      if (n - full * SPIRAL_SIZE > 1) spiral(full * SPIRAL_SIZE, n - full * SPIRAL_SIZE);
    }
    return a;
  }

  // Turn from pose a to pose b: {word, length, points}.
  function turn(a, b, r, type, step) {
    if (type === 'rs') {
      const c = ReedsShepp.candidates(a, b, r)[0];
      return { word: c.word, length: c.length, points: ReedsShepp.samplePath(a, c.segs, r, step) };
    }
    const c = DubinsCore.shortestPath(a, b, r);
    return { word: c.word, length: c.length, points: DubinsCore.samplePath(a, c.word, c.tpq, r, step) };
  }

  const inside = (poly, p) => poly.every((a, i) => {
    const b = poly[(i + 1) % poly.length];
    return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x) >= -1e-6 * Math.hypot(b.x - a.x, b.y - a.y);
  });

  // opts: {width, headland, radius, objective: 'count' | 'length' | 'coverage' |
  // 'manual', angle (rad, used if manual), pattern, turns: 'dubins' | 'rs',
  // angleStep (rad), sampleStep}
  function plan(field, opts) {
    const { width: w, headland, radius, objective, pattern, turns: type } = opts;
    const inner = mainland(field, headland);
    if (!inner.length) return { inner, swaths: [], turns: [] };
    const angle = objective === 'manual' ? opts.angle
      : bestAngle(inner, w, objective, opts.angleStep || DEG);
    const poly = inner.map((p) => rotate(p, -angle));
    const flat = swathsRotated(poly, w);
    if (!flat.length) return { inner, angle, swaths: [], turns: [] };

    // The travel direction alternates along the route.
    const swaths = order(flat.length, pattern).map((index, i) => {
      const s = flat[index], forward = i % 2 === 0, th = forward ? angle : angle + Math.PI;
      const a = rotate({ x: forward ? s.x0 : s.x1, y: s.y }, angle);
      const b = rotate({ x: forward ? s.x1 : s.x0, y: s.y }, angle);
      return { index, start: { ...a, th }, end: { ...b, th }, length: s.x1 - s.x0 };
    });
    const turns = [];
    let straight = 0, outside = 0;
    for (let i = 1; i < swaths.length; i++) {
      const a = swaths[i - 1].end, b = swaths[i].start;
      const t = turn(a, b, radius, type, opts.sampleStep || 0.2);
      t.leaves = !t.points.every((p) => inside(field, p));
      if (t.leaves) outside++;
      straight += Math.hypot(b.x - a.x, b.y - a.y);
      turns.push(t);
    }
    const swathLength = totalLength(flat);
    const turnLength = turns.reduce((s, t) => s + t.length, 0);
    return {
      inner, angle, swaths, turns, outside,
      swathLength, turnLength,
      pathLength: swathLength + turnLength,
      inPlaceLength: swathLength + straight,
      coverage: coverage(poly, flat, w),
      mainlandRatio: area(inner) / area(field),
    };
  }

  return { area, isConvex, mainland, swathsRotated, coverage, cost, bestAngle, order, turn, plan };
})();
