// Earliest rendezvous of a Dubins car (unit speed) with a point moving on a
// circle, matching its heading. No DOM access. Requires dubins-core.js and
// path-to-circle.js.

const MovingPoint = (() => {
  const pose = (s, t) => PathToCircle.endPose(s.circle, s.rho, s.dir, s.a0 + s.dir * s.v * t / s.rho);

  // For each word, scan t until the word length equals t. Jumps are rejected.
  function solve(p0, s, r, tMax = 60, dt = 0.02) {
    const lag = (word, t) => { const w = PathToCircle.words(p0, pose(s, t), r)[word]; return w ? w.length - t : Infinity; };
    const previous = {};
    PathToCircle.WORDS.forEach((w) => { previous[w] = lag(w, 0); });
    for (let i = 1; i * dt <= tMax; i++) {
      const t = i * dt, row = PathToCircle.words(p0, pose(s, t), r);
      let best = null;
      for (const word of PathToCircle.WORDS) {
        const f = row[word] ? row[word].length - t : Infinity;
        if (previous[word] > 0 && f <= 0) {
          let lo = t - dt, hi = t;
          for (let k = 0; k < 50; k++) { const mid = (lo + hi) / 2; if (lag(word, mid) > 0) lo = mid; else hi = mid; }
          if (Math.abs(lag(word, hi)) < 1e-6 && (!best || hi < best.t)) {
            const end = pose(s, hi);
            best = { t: hi, word, tpq: PathToCircle.words(p0, end, r)[word].tpq, end };
          }
        }
        previous[word] = f;
      }
      if (best) return best;
    }
    return null;
  }

  return { pose, solve };
})();
