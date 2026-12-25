// Adapters that add the 3D planners to the front-page visualizer. Each planner
// returns {word, cost, points} with points {x, y, z}, sorted by cost. The start
// altitude is zero and both pitch angles are zero.
(function () {
  const P = window.Planners;
  const pose = (q, z) => ({ x: q.x, y: q.y, z, th: q.th, pitch: 0 });
  const bestPerWord = list => list.filter((c, i) => list.findIndex(d => d.word === c.word) === i);

  P['airplane-owen'] = {
    dim: 3,
    label: 'Dubins airplane (Owen, Beard, McLain)',
    solutions(start, goal, r, wind, o) {
      const p0 = pose(start, 0), p1 = pose(goal, o.z);
      return bestPerWord(DubinsAirplane.candidates(p0, p1, r, o.gmax)).map(c => ({
        word: c.word, cost: c.length,
        points: DubinsAirplane.sample(p0, c, Math.max(r / 20, c.horizontal / 1500)),
      }));
    },
  };

  P['curvature-pitch'] = {
    dim: 3,
    label: '3D curvature and pitch (V\u00e1\u0148a et al.)',
    solutions(start, goal, r, wind, o) {
      const p0 = pose(start, 0), p1 = pose(goal, o.z);
      return Dubins3DCurvature.candidates(p0, p1, r, -o.gmax, o.gmax).map(c => ({
        word: c.word, cost: c.length,
        points: Dubins3DCurvature.sample(p0, c, Math.max(r / 20, c.length / 1500)),
      }));
    },
  };

  P['airplane-time'] = {
    dim: 3,
    label: 'Dubins airplane, time-optimal (Chitsaz, LaValle)',
    solutions(start, goal, r, wind, o) {
      const p0 = pose(start, 0), p1 = pose(goal, o.z);
      const res = Chitsaz.solve(p0, p1, r, Math.tan(o.gmax));
      return res.solutions.slice(0, 6).map(s => {
        const total = Chitsaz.pathLength(s.segs), n = Math.max(2, Math.ceil(total / 0.05));
        const points = [];
        for (let i = 0; i <= n; i++) {
          const q = Chitsaz.poseAt(p0, s.segs, total * i / n);
          points.push({ x: q.x, y: q.y, z: o.z * i / n });
        }
        return { word: s.label, cost: total, points };
      });
    },
  };

  // Start and goal are latitude, longitude, and heading on the unit sphere.
  P.sphere = {
    dim: 3,
    sphere: true,
    label: 'Dubins on a sphere (Darbha et al.)',
    solutions(start, goal, r) {
      const S = window.DubinsSphere;
      const R0 = S.frame(start.lat, start.lon, start.th), R1 = S.frame(goal.lat, goal.lon, goal.th);
      return S.candidates(R0, R1, r).map(c => ({
        word: c.word, cost: c.cost,
        points: S.sample(R0, c.word, c.angles, r, 0.02).map(q => ({ x: q[0], y: q[1], z: q[2] })),
      }));
    },
  };
})();
