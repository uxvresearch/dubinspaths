// Reeds-Shepp car (Reeds and Shepp, 1990, Sec. 8). The base formulas and their
// symmetry transformations are adapted from ReedsSheppStateSpace.cpp of the
// Open Motion Planning Library (OMPL), Copyright (c) 2010, Rice University,
// BSD 3-Clause License (https://ompl.kavrakilab.org/license.html).
//
// This is an unofficial port. The OMPL source file names Mark Moll as its author.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// * Redistributions of source code must retain the above copyright
//   notice, this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above
//   copyright notice, this list of conditions and the following
//   disclaimer in the documentation and/or other materials provided
//   with the distribution.
// * Neither the name of the Rice University nor the names of its
//   contributors may be used to endorse or promote products derived
//   from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
// LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
// ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// A segment is [letter, s]; s is the signed arc length divided by the turning radius.
const ReedsShepp = (() => {
  const PI = Math.PI, ZERO = 1e-10;
  const mod = (a) => { a %= 2 * PI; if (a < -PI) a += 2 * PI; else if (a > PI) a -= 2 * PI; return a; };
  const polar = (x, y) => [Math.hypot(x, y), Math.atan2(y, x)];
  function tauOmega(u, v, xi, eta, phi) {
    const d = mod(u - v), a = Math.sin(u) - Math.sin(d), b = Math.cos(u) - Math.cos(d) - 1;
    const t1 = Math.atan2(eta * a - xi * b, xi * a + eta * b);
    const t2 = 2 * (Math.cos(d) - Math.cos(v) - Math.cos(u)) + 3;
    const tau = t2 < 0 ? mod(t1 + PI) : mod(t1);
    return [tau, mod(tau - u + v - phi)];
  }
  function f81(x, y, phi) {
    const [u, t] = polar(x - Math.sin(phi), y - 1 + Math.cos(phi)), v = mod(phi - t);
    return t >= -ZERO && v >= -ZERO ? [['L', t], ['S', u], ['L', v]] : null;
  }
  function f82(x, y, phi) {
    const [u1, t1] = polar(x + Math.sin(phi), y - 1 - Math.cos(phi));
    if (u1 * u1 < 4) return null;
    const u = Math.sqrt(u1 * u1 - 4), t = mod(t1 + Math.atan2(2, u)), v = mod(t - phi);
    return t >= -ZERO && v >= -ZERO ? [['L', t], ['S', u], ['R', v]] : null;
  }
  function f83(x, y, phi) {
    const [r, th] = polar(x - Math.sin(phi), y - 1 + Math.cos(phi));
    if (r > 4) return null;
    const u = -2 * Math.asin(r / 4), t = mod(th + u / 2 + PI), v = mod(phi - t + u);
    return t >= -ZERO && u <= ZERO ? [['L', t], ['R', u], ['L', v]] : null;
  }
  function f87(x, y, phi) {
    const xi = x + Math.sin(phi), eta = y - 1 - Math.cos(phi), rho = (2 + Math.hypot(xi, eta)) / 4;
    if (rho > 1) return null;
    const u = Math.acos(rho), [t, v] = tauOmega(u, -u, xi, eta, phi);
    return t >= -ZERO && v <= ZERO ? [['L', t], ['R', u], ['L', -u], ['R', v]] : null;
  }
  function f88(x, y, phi) {
    const xi = x + Math.sin(phi), eta = y - 1 - Math.cos(phi), rho = (20 - xi * xi - eta * eta) / 16;
    if (rho < 0 || rho > 1) return null;
    const u = -Math.acos(rho);
    if (u < -PI / 2) return null;
    const [t, v] = tauOmega(u, u, xi, eta, phi);
    return t >= -ZERO && v >= -ZERO ? [['L', t], ['R', u], ['L', u], ['R', v]] : null;
  }
  function f89(x, y, phi) {
    const [rho, th] = polar(x - Math.sin(phi), y - 1 + Math.cos(phi));
    if (rho < 2) return null;
    const r = Math.sqrt(rho * rho - 4), u = 2 - r, t = mod(th + Math.atan2(r, -2)), v = mod(phi - PI / 2 - t);
    return t >= -ZERO && u <= ZERO && v <= ZERO ? [['L', t], ['R', -PI / 2], ['S', u], ['L', v]] : null;
  }
  function f810(x, y, phi) {
    const xi = x + Math.sin(phi), eta = y - 1 - Math.cos(phi), [rho, t] = polar(-eta, xi);
    if (rho < 2) return null;
    const u = 2 - rho, v = mod(t + PI / 2 - phi);
    return t >= -ZERO && u <= ZERO && v <= ZERO ? [['L', t], ['R', -PI / 2], ['S', u], ['R', v]] : null;
  }
  function f811(x, y, phi) {
    const xi = x + Math.sin(phi), eta = y - 1 - Math.cos(phi), rho = Math.hypot(xi, eta);
    if (rho < 2) return null;
    const u = 4 - Math.sqrt(rho * rho - 4);
    if (u > ZERO) return null;
    const t = mod(Math.atan2((4 - u) * xi - 2 * eta, -2 * xi + (u - 4) * eta)), v = mod(t - phi);
    return t >= -ZERO && v >= -ZERO ? [['L', t], ['R', -PI / 2], ['S', u], ['L', -PI / 2], ['R', v]] : null;
  }
  const SWAP = { L: 'R', R: 'L', S: 'S' };
  // [formula, whether the reversed-order ("backwards") transformation applies]
  const FORMULAS = [[f81, false], [f82, false], [f83, true], [f87, false], [f88, false], [f89, true], [f810, true], [f811, false]];

  function end(segs) {
    let x = 0, y = 0, th = 0;
    for (const [l, s] of segs) {
      if (l === 'S') { x += s * Math.cos(th); y += s * Math.sin(th); }
      else {
        const k = l === 'L' ? 1 : -1;
        x += k * (Math.sin(th + k * s) - Math.sin(th));
        y -= k * (Math.cos(th + k * s) - Math.cos(th));
        th += k * s;
      }
    }
    return [x, y, th];
  }

  // All candidates, sorted by length: [{word, length, segs}].
  function candidates(start, goal, r) {
    const dx = goal.x - start.x, dy = goal.y - start.y, c = Math.cos(start.th), s = Math.sin(start.th);
    const x = (c * dx + s * dy) / r, y = (-s * dx + c * dy) / r, phi = mod(goal.th - start.th);
    const out = [], seen = new Set();
    for (const [f, hasBack] of FORMULAS) {
      for (const back of hasBack ? [false, true] : [false]) {
        const bx = back ? x * Math.cos(phi) + y * Math.sin(phi) : x;
        const by = back ? x * Math.sin(phi) - y * Math.cos(phi) : y;
        for (const flip of [1, -1]) {
          for (const refl of [1, -1]) {
            let segs = f(flip * bx, refl * by, flip * refl * phi);
            if (!segs) continue;
            segs = segs.map(([l, q]) => [refl > 0 ? l : SWAP[l], flip * q]);
            if (back) segs.reverse();
            segs = segs.filter(([, q]) => Math.abs(q) > 1e-9);
            const [ex, ey, eth] = end(segs);
            if (Math.hypot(ex - x, ey - y) > 1e-6 || Math.abs(mod(eth - phi)) > 1e-6) continue;
            const key = segs.map(([l, q]) => l + q.toFixed(7)).join();
            if (seen.has(key)) continue;
            seen.add(key);
            out.push({
              word: segs.map(([l, q]) => l + (q > 0 ? '+' : '-')).join(' '),
              length: r * segs.reduce((a, [, q]) => a + Math.abs(q), 0),
              segs,
            });
          }
        }
      }
    }
    return out.sort((a, b) => a.length - b.length);
  }

  function samplePath(start, segs, r, step = 0.04) {
    let { x, y, th } = start;
    const pts = [{ x, y, th }];
    for (const [l, s] of segs) {
      const n = Math.max(1, Math.ceil(Math.abs(s) * r / step)), d = s / n;
      for (let i = 0; i < n; i++) {
        if (l === 'S') { x += d * r * Math.cos(th); y += d * r * Math.sin(th); }
        else {
          const k = l === 'L' ? 1 : -1;
          x += k * r * (Math.sin(th + k * d) - Math.sin(th));
          y -= k * r * (Math.cos(th + k * d) - Math.cos(th));
          th += k * d;
        }
        pts.push({ x, y, th, rev: d < 0 });
      }
    }
    return pts;
  }

  return { candidates, samplePath };
})();

window.Planners = window.Planners || {};
window.Planners['reeds-shepp'] = {
  label: 'Reeds-Shepp car',
  solutions(start, goal, r) {
    return ReedsShepp.candidates(start, goal, r)
      .map((c) => ({ word: c.word, cost: c.length, points: ReedsShepp.samplePath(start, c.segs, r) }));
  },
};
