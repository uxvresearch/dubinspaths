// Path of prescribed length for one Dubins car (no DOM). Port of
// code/prescribed_length.py, which gives the source of the attainable set.
// Requires js/dubins-core.js and js/cooperative-timing.js.

const PrescribedLength = (() => {
  const Coop = typeof CoopTiming !== 'undefined' ? CoopTiming : require('./cooperative-timing.js');
  const TWO_PI = 2 * Math.PI, TOL = 1e-9;
  const turnDiff = (a) => a - TWO_PI * Math.round(a / TWO_PI);

  const same = Coop.samePose, dubinsWords = Coop.wordsAll;

  function shortest(p0, p1, r) {
    let best = { word: '', segs: [], length: 0 };
    if (same(p0, p1)) return best;
    best.length = Infinity;
    for (const [word, segs] of Object.entries(dubinsWords(p0, p1, r))) {
      const length = Coop.pathLength(segs);
      if (length < best.length) best = { word, segs, length };
    }
    return best;
  }

  // Closed intervals of attainable lengths (the upper end may be Infinity).
  // reason: "gap", "ccc", "turn", "straight", "circles", or "order".
  function attainable(p0, p1, r) {
    const { lm, word, reason, l1, l2 } = Coop.classify(p0, p1, r);
    const intervals = l1 === null ? [[lm, Infinity]] : [[lm, l1], [l2, Infinity]];
    return { lm, word, reason, intervals };
  }

  const isAttainable = (info, length) => info.intervals.some(([lo, hi]) => length >= lo - TOL && length <= hi + TOL);

  // Segments [kind, length, radius] of a path of the given length, or null.
  function path(p0, p1, r, length) {
    const info = attainable(p0, p1, r);
    if (!isAttainable(info, length)) return null;
    if (same(p0, p1)) return length < TOL ? [] : [['L', length, length / TWO_PI]];
    if (length < info.lm + TOL) return shortest(p0, p1, r).segs;
    // In the ill-conditioned cases of degenerate words, the constructions are
    // repeated with the goal moved forward by a very small distance.
    for (const shift of [0, 1e-7 * r]) {
      const goal = { x: p1.x + shift * Math.cos(p1.th), y: p1.y + shift * Math.sin(p1.th), th: p1.th };
      const segs = Coop.ELONGATE.exact(p0, goal, r, length);
      if (!segs) continue;
      const end = Coop.endPose(p0, segs);
      const miss = Math.hypot(end.x - p1.x, end.y - p1.y) + Math.abs(turnDiff(end.th - p1.th));
      if (miss <= 1e-5 && Math.abs(Coop.pathLength(segs) - length) <= 1e-5) return segs;
    }
    return null;
  }

  return { attainable, isAttainable, path, shortest };
})();

if (typeof module !== 'undefined') module.exports = PrescribedLength;
