// closed-form expressions for the six words follow src/dubins.c of Andrew
// Walker's dubins-curves (https://github.com/AndrewWalker/Dubins-Curves), and
// this file is an unofficial adaptation of that code. The parametrization is
// due to Shkel and Lumelsky (2001); see also LaValle, Planning Algorithms,
// Section 15.3.
//
// Notice for dubins-curves (MIT License):
//
// Copyright (c) 2008-2018, Andrew Walker
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

const DubinsCore = (() => {
  const TWO_PI = 2 * Math.PI;
  // Round-off can give 2*pi for an angle that is zero.
  const mod2pi = (theta) => { const a = ((theta % TWO_PI) + TWO_PI) % TWO_PI; return TWO_PI - a < 1e-12 ? 0 : a; };

  function candidates(alpha, beta, D) {
    const sa = Math.sin(alpha), ca = Math.cos(alpha);
    const sb = Math.sin(beta), cb = Math.cos(beta);
    const cab = Math.cos(alpha - beta);
    const out = {};

    // LSL
    {
      const tmp0 = D + sa - sb;
      const pSq = 2 + D * D - 2 * cab + 2 * D * (sa - sb);
      if (pSq >= -1e-12) {
        const p = Math.sqrt(Math.max(0, pSq));
        const tmp1 = Math.hypot(cb - ca, tmp0) < 1e-12 ? alpha : Math.atan2(cb - ca, tmp0);
        const t = mod2pi(-alpha + tmp1);
        const q = mod2pi(beta - tmp1);
        out.LSL = [t, p, q];
      }
    }
    // RSR
    {
      const tmp0 = D - sa + sb;
      const pSq = 2 + D * D - 2 * cab + 2 * D * (sb - sa);
      if (pSq >= -1e-12) {
        const p = Math.sqrt(Math.max(0, pSq));
        const tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? alpha : Math.atan2(ca - cb, tmp0);
        const t = mod2pi(alpha - tmp1);
        const q = mod2pi(-beta + tmp1);
        out.RSR = [t, p, q];
      }
    }
    // LSR
    {
      const pSq = -2 + D * D + 2 * cab + 2 * D * (sa + sb);
      if (pSq >= -1e-15) {
        const p = Math.sqrt(Math.max(0, pSq));
        const tmp2 = Math.atan2(-ca - cb, D + sa + sb) - Math.atan2(-2, p);
        const t = mod2pi(-alpha + tmp2);
        const q = mod2pi(-mod2pi(beta) + tmp2);
        out.LSR = [t, p, q];
      }
    }
    // RSL
    {
      const pSq = D * D - 2 + 2 * cab - 2 * D * (sa + sb);
      if (pSq >= -1e-15) {
        const p = Math.sqrt(Math.max(0, pSq));
        const tmp2 = Math.atan2(ca + cb, D - sa - sb) - Math.atan2(2, p);
        const t = mod2pi(alpha - tmp2);
        const q = mod2pi(beta - tmp2);
        out.RSL = [t, p, q];
      }
    }
    // RLR
    {
      const tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8;
      if (Math.abs(tmp) <= 1 + 1e-12) {
        const p = mod2pi(TWO_PI - Math.acos(Math.max(-1, Math.min(1, tmp))));
        const tmp0 = D - sa + sb;
        const tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? alpha : Math.atan2(ca - cb, tmp0);
        const t = mod2pi(alpha - tmp1 + p / 2);
        const q = mod2pi(alpha - beta - t + p);
        out.RLR = [t, p, q];
      }
    }
    // LRL
    {
      const tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8;
      if (Math.abs(tmp) <= 1 + 1e-12) {
        const p = mod2pi(TWO_PI - Math.acos(Math.max(-1, Math.min(1, tmp))));
        const tmp0 = D + sa - sb;
        const tmp1 = Math.hypot(ca - cb, tmp0) < 1e-12 ? -alpha : Math.atan2(ca - cb, tmp0);
        const t = mod2pi(-alpha - tmp1 + p / 2);
        const q = mod2pi(mod2pi(beta) - alpha - t + p);
        out.LRL = [t, p, q];
      }
    }
    return out;
  }

  // p0, p1: {x,y,th}. r: turning radius. Returns {word, length, tpq} or null.
  function shortestPath(p0, p1, r) {
    const dx = p1.x - p0.x, dy = p1.y - p0.y;
    const D = Math.hypot(dx, dy) / r;
    const theta = Math.atan2(dy, dx);
    const alpha = mod2pi(p0.th - theta);
    const beta = mod2pi(p1.th - theta);
    const cands = candidates(alpha, beta, D);

    let best = null;
    for (const word of Object.keys(cands)) {
      const tpq = cands[word];
      const L = (tpq[0] + tpq[1] + tpq[2]) * r;
      if (!best || L < best.length) best = { word, length: L, tpq };
    }
    return best;
  }

  // Sample the path into a polyline of {x,y,th}, roughly `step` apart.
  function samplePath(p0, word, tpq, r, step = 0.05) {
    const types = { L: 1, S: 0, R: -1 };
    let x = p0.x, y = p0.y, th = p0.th;
    const pts = [{ x, y, th }];
    for (let i = 0; i < 3; i++) {
      const letter = word[i];
      const length = tpq[i] * r;
      const n = Math.max(1, Math.round(length / step));
      const ds = length / n;
      const sgn = types[letter];
      for (let k = 0; k < n; k++) {
        if (letter === 'S') {
          x += ds * Math.cos(th);
          y += ds * Math.sin(th);
        } else {
          const dth = (sgn / r) * ds;
          x += r * (Math.sin(th + dth) - Math.sin(th)) * sgn;
          y += r * (-Math.cos(th + dth) + Math.cos(th)) * sgn;
          th += dth;
        }
        pts.push({ x, y, th });
      }
    }
    return pts;
  }

  return { mod2pi, candidates, shortestPath, samplePath };
})();
