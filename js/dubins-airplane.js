// Dubins airplane (Owen, Beard, and McLain, doi:10.1007/978-90-481-9707-1_120).
// Minimum turn radius in the horizontal plane, maximum flight path angle, and a
// constant flight path angle along each path. The altitude cases are organized
// as in OwenStateSpace of OMPL (https://github.com/ompl/ompl) by Mark Moll.
// Requires dubins-core.js. Same method as code/dubins_airplane.py.
// Parts that follow OMPL are under the BSD 3-Clause License:
// Copyright (c) 2024, Metron, Inc. All rights reserved.
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
// (1) redistributions of source code must retain the above copyright notice,
// this list of conditions and the following disclaimer; (2) redistributions in
// binary form must reproduce the above copyright notice, this list of
// conditions and the following disclaimer in the documentation and/or other
// materials provided with the distribution; (3) neither the name of Metron,
// Inc. nor the names of its contributors may be used to endorse or promote
// products derived from this software without specific prior written
// permission. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
// CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT
// NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
// OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
// WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
// OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF
// ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

const DubinsAirplane = (() => {
  const TWO_PI = 2 * Math.PI;
  const SIGN = { L: 1, S: 0, R: -1 };
  const mod2pi = DubinsCore.mod2pi;
  const total = segs => segs.reduce((a, s) => a + s[1], 0);

  // All feasible planar words: {word: {segs, length}}; segs are [letter, length, radius].
  function words(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, th = Math.atan2(dy, dx);
    const c = DubinsCore.candidates(mod2pi(p0.th - th), mod2pi(p1.th - th), Math.hypot(dx, dy) / r);
    const out = {};
    for (const w of Object.keys(c)) {
      const segs = c[w].map((v, i) =>
        [w[i], (w[i] !== 'S' && v > TWO_PI - 1e-9 ? 0 : v) * r, r]); // drop round-off circles
      out[w] = { segs, length: total(segs) };
    }
    return out;
  }

  function advance(p, letter, length, r) {
    const s = SIGN[letter];
    if (s === 0) return { x: p.x + length * Math.cos(p.th), y: p.y + length * Math.sin(p.th), th: p.th };
    const th = p.th + s * length / r;
    return { x: p.x + s * r * (Math.sin(th) - Math.sin(p.th)),
             y: p.y - s * r * (Math.cos(th) - Math.cos(p.th)), th };
  }

  // Pose from which an arc of angle phi ends at the goal pose.
  function backedUp(g, letter, phi, r) {
    const s = SIGN[letter], th = g.th - s * phi;
    return { x: g.x - s * r * (Math.sin(g.th) - Math.sin(th)),
             y: g.y + s * r * (Math.cos(g.th) - Math.cos(th)), th };
  }

  // Roots of f on a grid by bisection. Sign changes at jumps are rejected.
  function root(f, grid) {
    let a = grid[0], fa = f(a);
    for (let i = 1; i < grid.length; i++) {
      const b = grid[i], fb = f(b);
      if (fa !== null && fb !== null && (fa <= 0) !== (fb <= 0)) {
        let lo = a, hi = b, flo = fa;
        for (let k = 0; k < 60; k++) {
          const mid = (lo + hi) / 2, fm = f(mid);
          if (fm === null) break;
          if ((fm <= 0) === (flo <= 0)) { lo = mid; flo = fm; } else hi = mid;
        }
        for (const x of [lo, hi]) {
          const v = f(x);
          if (v !== null && Math.abs(v) < 1e-7) return x;
        }
      }
      a = b; fa = fb;
    }
    return null;
  }

  // Feasible candidate paths, shortest first. p: {x, y, z, th}.
  function candidates(p0, p1, rmin, gmax) {
    const dz = p1.z - p0.z, need = Math.abs(dz) / Math.tan(gmax);
    const base = words(p0, p1, rmin);
    const short = Object.keys(base).reduce((a, b) => base[b].length < base[a].length ? b : a);
    const lmin = base[short].length;
    const out = [];
    const add = (kind, word, segments, radius, place = '', turn = '') => {
      const h = total(segments);
      if (h * Math.tan(gmax) < Math.abs(dz) - 1e-6) return;
      out.push({ kind, word, segments, radius, place, turn, horizontal: h,
                 length: Math.hypot(h, dz), pitch: h > 0 ? Math.atan2(dz, h) : 0 });
    };

    for (const w in base) if (base[w].length >= need - 1e-9) add('Dubins word', w, base[w].segs, rmin);

    if (need > lmin) {
      const k = Math.floor((need - lmin) / (TWO_PI * rmin));
      for (const w in base) { // larger radius, with k full turns (high altitude)
        for (const kk of new Set([k, Math.max(k - 1, 0)])) {
          const f = r => {
            const c = words(p0, p1, r)[w];
            return c ? c.length + TWO_PI * kk * r - need : null;
          };
          let rhi = kk ? need / (TWO_PI * kk) * 1.01 : Math.max(need, 2 * rmin);
          rhi = Math.max(rhi, 1.01 * rmin);
          const r = root(f, Array.from({ length: 121 }, (_, i) => rmin * Math.pow(rhi / rmin, i / 120)));
          if (r === null) continue;
          const segs = words(p0, p1, r)[w].segs;
          if (kk === 0) { add('widened radius', w, segs, r); continue; }
          for (const turn of ['L', 'R']) {
            const helix = [[turn, TWO_PI * kk * r, r]];
            add('helix', w, helix.concat(segs), r, 'start', turn);
            add('helix', w, segs.concat(helix), r, 'end', turn);
          }
        }
      }
      if (k === 0) { // intermediate arc (medium altitude)
        const grid = Array.from({ length: 181 }, (_, i) => TWO_PI * i / 180);
        for (const place of ['start', 'end']) for (const turn of ['L', 'R']) for (const w in base) {
          const ends = phi => place === 'start'
            ? [advance(p0, turn, phi * rmin, rmin), p1] : [p0, backedUp(p1, turn, phi, rmin)];
          const g = phi => {
            const c = words(...ends(phi), rmin)[w];
            return c ? phi * rmin + c.length - need : null;
          };
          const phi = root(g, grid);
          if (phi === null) continue;
          const arc = [[turn, phi * rmin, rmin]], segs = words(...ends(phi), rmin)[w].segs;
          add('intermediate arc', w, place === 'start' ? arc.concat(segs) : segs.concat(arc), rmin, place, turn);
        }
      }
      // Always feasible: full turns at minimum radius and a reduced pitch.
      const n = Math.ceil((need - lmin) / (TWO_PI * rmin));
      add('full turns, reduced pitch', short, [['L', TWO_PI * n * rmin, rmin]].concat(base[short].segs),
          rmin, 'start', 'L');
    }

    // Ties: climb first (helix or arc at the start), descend last (at the end).
    const pref = dz >= 0 ? 'start' : 'end';
    const key = c => [Math.round(c.length * 1e6), c.place !== '' && c.place !== pref ? 1 : 0,
                      c.word !== short ? 1 : 0, c.radius];
    return out.sort((a, b) => {
      const u = key(a), v = key(b);
      for (let i = 0; i < 4; i++) if (u[i] !== v[i]) return u[i] - v[i];
      return 0;
    });
  }

  function lowerBound(p0, p1, rmin, gmax) {
    const lmin = Math.min(...Object.values(words(p0, p1, rmin)).map(w => w.length));
    const dz = Math.abs(p1.z - p0.z);
    return Math.max(Math.hypot(lmin, dz), dz / Math.sin(gmax));
  }

  // Polyline of {x, y, z, th, pitch, s}; s is the horizontal distance traveled.
  function sample(p0, path, step) {
    let pose = p0, s = 0;
    const k = Math.tan(path.pitch);
    const pts = [{ x: p0.x, y: p0.y, z: p0.z, th: p0.th, pitch: path.pitch, s: 0 }];
    for (const [letter, length, r] of path.segments) {
      const n = Math.max(1, Math.ceil(length / step));
      for (let i = 1; i <= n; i++) {
        const q = advance(pose, letter, length * i / n, r), d = s + length * i / n;
        pts.push({ x: q.x, y: q.y, z: p0.z + k * d, th: q.th, pitch: path.pitch, s: d });
      }
      pose = advance(pose, letter, length, r);
      s += length;
    }
    return pts;
  }

  return { words, advance, candidates, lowerBound, sample, SIGN };
})();
