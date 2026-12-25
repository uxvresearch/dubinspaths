// Generalized multispeed Dubins motion model: Dubins words in which each
// segment has its own constant speed. No DOM access.
//
// Method: J. P. Wilson, S. Gupta, and T. A. Wettergren, "Generalized
// multispeed Dubins motion model," IEEE Trans. Robotics, 2025 (Propositions
// III.3 and III.4). Authors' C++ library (MIT license):
// https://github.com/LinksLabUConn/GMDM
// This is an unofficial implementation written for dubinspaths.com.
//
// Notice for GMDM (MIT License), included because the closed-form expressions
// closely parallel those in src/gmdm/GMDM.cpp of that library:
//
// Copyright (c) 2025 LinksLabUConn
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

const Multispeed = (() => {
  const TAU = 2 * Math.PI;
  const WORDS = ['LSL', 'LSR', 'RSL', 'RSR', 'LRL', 'RLR'];

  function speeds(k, vmin, vmax) {
    if (k === 1) return [vmax];
    return Array.from({ length: k }, (_, i) => vmin + i * (vmax - vmin) / (k - 1));
  }

  // Turn angle in [0, 2 pi) in direction d (+1 left, -1 right).
  function sweep(d, from, to) {
    const a = (((d * (to - from)) % TAU) + TAU) % TAU;
    return a > TAU - 1e-9 ? 0 : a;
  }

  // Segment durations for one word and one speed per segment, or null. Turns
  // use the maximum turn rate w, so a turn at speed v has radius v / w.
  function solve(p0, p1, word, v, w) {
    const dir = [...word].map((c) => (c === 'L' ? 1 : c === 'R' ? -1 : 0));
    const [r1, r2, r3] = dir.map((d, i) => d * v[i] / w);
    const a = p1.x - p0.x + r1 * Math.sin(p0.th) - r3 * Math.sin(p1.th);
    const b = p1.y - p0.y - r1 * Math.cos(p0.th) + r3 * Math.cos(p1.th);
    const d = Math.hypot(a, b), base = -Math.atan2(-b, a);

    if (dir[1] === 0) {
      const r31 = r3 - r1, sq = d * d - r31 * r31;
      if (sq < -1e-12) return null;
      const th1 = d > 1e-12 ? base + Math.asin(Math.max(-1, Math.min(1, -r31 / d))) : p0.th;
      return [sweep(dir[0], p0.th, th1) / w, Math.sqrt(Math.max(0, sq)) / v[1],
        sweep(dir[2], th1, p1.th) / w];
    }

    const r12 = r1 - r2, r23 = r2 - r3;
    if (d < 1e-12) return null;
    let q1 = (d * d + r12 * r12 - r23 * r23) / (2 * r12 * d);
    let q2 = (d * d + r23 * r23 - r12 * r12) / (2 * r23 * d);
    if (Math.abs(q1) > 1 + 1e-12 || Math.abs(q2) > 1 + 1e-12) return null;
    q1 = Math.max(-1, Math.min(1, q1)); q2 = Math.max(-1, Math.min(1, q2));
    const th1 = base + Math.PI - Math.asin(q1), th2 = base + Math.PI - Math.asin(q2);
    return [sweep(dir[0], p0.th, th1) / w, sweep(dir[1], th1, th2) / w,
      sweep(dir[2], th2, p1.th) / w];
  }

  // All candidates with k speeds, sorted by travel time. As in the paper's
  // GMDM' set, the straight segment is flown at vmax.
  function candidates(p0, p1, { k = 2, vmin = 0.3, vmax = 1, w = 1 } = {}) {
    const set = speeds(k, vmin, vmax), out = [];
    for (const word of WORDS)
      for (const v1 of set)
        for (const v2 of word[1] === 'S' ? [vmax] : set)
          for (const v3 of set) {
            const v = [v1, v2, v3], tau = solve(p0, p1, word, v, w);
            if (tau) out.push({ word, v, tau, time: tau[0] + tau[1] + tau[2] });
          }
    return out.sort((a, b) => a.time - b.time);
  }

  // Poses along a path, roughly `step` apart, with the speed v of each point.
  function sample(p0, c, w, step = 0.04) {
    let { x, y, th } = p0;
    const pts = [{ x, y, th, v: c.v[0] }];
    [...c.word].forEach((letter, i) => {
      const v = c.v[i], d = letter === 'L' ? 1 : letter === 'R' ? -1 : 0;
      const n = Math.ceil(v * c.tau[i] / step), h = c.tau[i] / n;
      pts.push({ x, y, th, v });
      for (let j = 0; j < n; j++) {
        if (!d) {
          x += v * h * Math.cos(th); y += v * h * Math.sin(th);
        } else {
          const R = d * v / w, next = th + d * w * h;
          x += R * (Math.sin(next) - Math.sin(th));
          y -= R * (Math.cos(next) - Math.cos(th));
          th = next;
        }
        pts.push({ x, y, th, v });
      }
    });
    return pts;
  }

  // Short name of a candidate. With two speeds, + is vmax and - is vmin.
  function name(c, k) {
    return [...c.word].map((letter, i) => {
      if (k === 1) return letter;
      if (k === 2) return letter + (c.v[i] > c.vmin + 1e-9 ? '+' : '-');
      return letter + c.v[i].toFixed(2) + (i < 2 ? ' ' : '');
    }).join('');
  }

  return { speeds, solve, candidates, sample, name };
})();

// Front-page planner: two speeds (0.3 and 1) and a turn radius r at full speed.
// The cost is the travel time.
if (typeof window !== 'undefined') {
  window.Planners = window.Planners || {};
  window.Planners.multispeed = {
    label: 'Multispeed Dubins',
    solutions(start, goal, r) {
      const w = 1 / r;
      return Multispeed.candidates(start, goal, { w }).map((c) => ({
        word: Multispeed.name({ ...c, vmin: 0.3 }, 2), cost: c.time,
        points: Multispeed.sample(start, c, w),
      }));
    },
  };
}

if (typeof module !== 'undefined') module.exports = Multispeed;
