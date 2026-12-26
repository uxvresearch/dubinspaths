// 3D Dubins path with bounded curvature and pitch angle (Vana, Alves Neto,
// Faigl, and Macharet, ICRA 2020, doi:10.1109/ICRA40945.2020.9197084).
// Follows the authors' code, https://github.com/comrob/Dubins3D.jl, with each
// horizontal word optimized separately, a grid search over the radius
// multiplier, and pitch limits checked on both vertical arcs.
// Requires dubins-core.js and dubins-airplane.js (planar primitives).
//
// Notice for Dubins3D.jl (BSD 2-Clause License):
// Copyright (c) 2020, Petr Vana. All rights reserved.
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
// 1. Redistributions of source code must retain the above copyright notice,
// this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
// this list of conditions and the following disclaimer in the documentation
// and/or other materials provided with the distribution.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

const Dubins3DCurvature = (() => {
  const TWO_PI = 2 * Math.PI;
  const { advance, SIGN } = DubinsAirplane;
  const CSC = ['LSL', 'RSR', 'LSR', 'RSL'];
  // radius multipliers: fine up to about 30, coarse up to 4000
  const GRID = Array.from({ length: 401 }, (_, i) => 1 + 1e-3 * Math.pow(3e4, i / 400))
    .concat(Array.from({ length: 60 }, (_, i) => 31 * Math.pow(130, (i + 1) / 60)));

  function horizontalWords(p0, p1, r) {
    const out = DubinsAirplane.words(p0, p1, r);
    // Same planar pose with an altitude change: one full circle.
    if (Math.hypot(p1.x - p0.x, p1.y - p0.y) < 1e-9 && Math.abs(Math.sin((p1.th - p0.th) / 2)) < 1e-9)
      out.LLL = { segs: [['L', TWO_PI * r, r]], length: TWO_PI * r };
    return out;
  }

  // Shortest CSC path from (0, z0, g0) to (h, z1, g1) within the pitch limits.
  function vertical(z0, g0, h, z1, g1, rv, gmin, gmax) {
    const words = DubinsAirplane.words({ x: 0, y: z0, th: g0 }, { x: h, y: z1, th: g1 }, rv);
    let best = null;
    for (const w of CSC) {
      if (!words[w]) continue;
      const { segs, length } = words[w];
      const gs = g0 + SIGN[w[0]] * segs[0][1] / rv;   // straight segment
      const ge = gs + SIGN[w[2]] * segs[2][1] / rv;   // end, not wrapped
      if (gs < gmin - 1e-9 || gs > gmax + 1e-9 || Math.abs(ge - g1) > 1e-6) continue;
      if (!best || length < best.length) best = { word: w, segs, length };
    }
    return best;
  }

  // Path with horizontal radius m*rmin (m > 1). word = null selects the
  // shortest horizontal word. Returns null if the pitch limits are violated.
  function build(p0, p1, rmin, gmin, gmax, m, word) {
    const rh = m * rmin, rv = 1 / Math.sqrt(1 / (rmin * rmin) - 1 / (rh * rh));
    const options = horizontalWords(p0, p1, rh);
    if (word === null)
      word = Object.keys(options).reduce((a, b) => options[b].length < options[a].length ? b : a);
    const hw = options[word];
    if (!hw || hw.length <= 1e-9) return null;
    const v = vertical(p0.z, p0.pitch, hw.length, p1.z, p1.pitch, rv, gmin, gmax);
    if (!v) return null;
    return { word, vword: v.word, m, rh, rv, hsegs: hw.segs, horizontal: hw.length,
             vsegs: v.segs, length: v.length };
  }

  // Shortest path for one horizontal word over the radius multiplier.
  function optimise(p0, p1, rmin, gmin, gmax, word) {
    const at = m => build(p0, p1, rmin, gmin, gmax, m, word);
    const all = GRID.map(at);
    const found = [];
    all.forEach((c, i) => { if (c) found.push(i); });
    if (!found.length) return null;
    // minima often lie on a feasibility limit
    const edges = found.filter(i => i > 0 && i < GRID.length - 1 && !(all[i - 1] && all[i + 1]));
    found.sort((a, b) => all[a].length - all[b].length);
    let best = all[found[0]];
    for (const i of edges) {
      for (const j of [i - 1, i + 1]) { // bisect toward an infeasible neighbor
        if (all[j]) continue;
        let a = GRID[i], b = GRID[j];
        for (let k = 0; k < 40; k++) {
          const mid = (a + b) / 2, d = at(mid);
          if (d) { a = mid; if (d.length < best.length) best = d; } else b = mid;
        }
      }
    }
    for (const i of found.slice(0, 4).concat(edges)) {
      let c = all[i];
      let step = (GRID[Math.min(i + 1, GRID.length - 1)] - GRID[Math.max(i - 1, 0)]) / 2;
      while (Math.abs(step) > 1e-9) {
        const d = at(Math.max(1 + 1e-9, c.m + step));
        if (d && d.length < c.length - 1e-12) { c = d; step *= 2; } else step *= -0.5;
      }
      if (c.length < best.length) best = c;
    }
    return best;
  }

  // Local search of Dubins3D.jl over m with the shortest horizontal word.
  function referenceSearch(p0, p1, rmin, gmin, gmax) {
    const at = m => build(p0, p1, rmin, gmin, gmax, m, null);
    let m = 1, best = null;
    while (!best && m < 5000) { m *= 2; best = at(m); }
    if (!best) return null;
    let step = 0.1;
    while (Math.abs(step) > 1e-10) {
      const d = at(Math.max(1 + 1e-9, best.m + step));
      if (d && d.length < best.length) { best = d; step *= 2; } else step *= -0.1;
    }
    return best;
  }

  // Best path for each horizontal word, shortest first. p: {x, y, z, th, pitch}.
  function candidates(p0, p1, rmin, gmin, gmax) {
    if (Math.hypot(p1.x - p0.x, p1.y - p0.y) < 1e-9 && Math.abs(p1.z - p0.z) < 1e-9
        && Math.abs(Math.sin((p1.th - p0.th) / 2)) < 1e-9 && Math.abs(p1.pitch - p0.pitch) < 1e-9) {
      return [{ word: 'S', vword: 'S', m: 1, rh: rmin, rv: Infinity,
                hsegs: [['S', 0, rmin]], horizontal: 0, vsegs: [['S', 0, rmin]], length: 0 }];
    }
    const out = {};
    for (const w of ['LSL', 'RSR', 'LSR', 'RSL', 'RLR', 'LRL', 'LLL']) {
      const c = optimise(p0, p1, rmin, gmin, gmax, w);
      if (c) out[w] = c;
    }
    const ref = referenceSearch(p0, p1, rmin, gmin, gmax);
    if (ref && (!out[ref.word] || ref.length < out[ref.word].length)) out[ref.word] = ref;
    // Level flight needs no vertical curvature, so the radius can be rmin (m = 1).
    if (Math.max(Math.abs(p1.z - p0.z), Math.abs(p0.pitch), Math.abs(p1.pitch)) < 1e-9) {
      const options = horizontalWords(p0, p1, rmin);
      const word = Object.keys(options).reduce((a, b) => options[b].length < options[a].length ? b : a);
      const { segs, length: h } = options[word];
      if (h > 0) {
        // A shorter result would be round-off.
        for (const w of Object.keys(out)) if (out[w].length <= h) delete out[w];
        out[word] = { word, vword: 'S', m: 1, rh: rmin, rv: Infinity, hsegs: segs,
                      horizontal: h, vsegs: [['S', h, rmin]], length: h };
      }
    }
    return Object.values(out).sort((a, b) => a.length - b.length);
  }

  // Polyline of {x, y, z, th, pitch, s}; s is the horizontal distance traveled.
  function sample(p0, path, step) {
    const ends = [];
    let pose = p0, s = 0, i = 0;
    for (const [letter, length, r] of path.hsegs) {
      ends.push({ a: s, b: s + length, pose, letter, r });
      pose = advance(pose, letter, length, r);
      s += length;
    }
    let vpose = { x: 0, y: p0.z, th: p0.pitch };
    const pts = [{ x: p0.x, y: p0.y, z: p0.z, th: p0.th, pitch: p0.pitch, s: 0 }];
    for (const [letter, length, r] of path.vsegs) {
      const n = Math.max(1, Math.ceil(length / step));
      for (let j = 1; j <= n; j++) {
        const v = advance(vpose, letter, length * j / n, r);
        while (i < ends.length - 1 && v.x > ends[i].b) i++;
        const e = ends[i], q = advance(e.pose, e.letter, v.x - e.a, e.r);
        pts.push({ x: q.x, y: q.y, z: v.y, th: q.th, pitch: v.th, s: v.x });
      }
      vpose = advance(vpose, letter, length, r);
    }
    return pts;
  }

  return { build, candidates, sample };
})();
