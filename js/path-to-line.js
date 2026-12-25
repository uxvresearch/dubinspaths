// Shortest Dubins path from a configuration onto a directed line, arriving
// aligned with the line. No DOM access. Requires dubins-core.js and
// path-to-circle.js.

const PathToLine = (() => {
  const N = 800, SPAN = 25;
  // Goal pose at signed distance s along the line.
  const pose = (line, s) => ({ x: line.x + s * Math.cos(line.th), y: line.y + s * Math.sin(line.th), th: line.th });

  // For each word, sample s along the line and refine the shortest samples.
  function solve(p0, line, r) {
    const s0 = (p0.x - line.x) * Math.cos(line.th) + (p0.y - line.y) * Math.sin(line.th);
    const at = (i) => s0 - SPAN + 2 * SPAN * i / N;
    const table = Array.from({ length: N + 1 }, (_, i) => PathToCircle.words(p0, pose(line, at(i)), r));
    let best = null;
    // Every sample close to the best sampled length is refined by resampling
    // its neighborhood, which also covers jumps in the length of a word.
    const ds = 2 * SPAN / N;
    for (const word of PathToCircle.WORDS) {
      const v = table.map((row) => (row[word] ? row[word].length : Infinity));
      v.forEach((len, i) => { if (len < Infinity && (!best || len < best.length)) best = { word, s: at(i), length: len }; });
    }
    const limit = best ? best.length + 2 * ds : 0;
    table.forEach((row, i) => {
      for (const word of PathToCircle.WORDS) {
        if (!row[word] || row[word].length > limit) continue;
        for (let j = -100; j <= 100; j++) {
          const s = at(i) + ds * j / 100, w = PathToCircle.words(p0, pose(line, s), r)[word];
          if (w && w.length < best.length) best = { word, s, length: w.length };
        }
      }
    });
    if (best) {
      best.end = pose(line, best.s);
      best.tpq = PathToCircle.words(p0, best.end, r)[best.word].tpq;
    }
    return best;
  }

  return { pose, solve };
})();
