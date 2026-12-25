// Short method description and fixed parameter values for each planner in the
// front-page visualizer. Constants that a module exposes are read from it.
(function () {
  const mr = window.MultiRadius.PAPER, ds = window.DecayingSpeed.DEFAULTS;
  const ratio = window.Planners.variable.ratio;
  const planar = 'unit speed, turn radius set by the slider';
  const climb = 'start altitude 0, start and goal pitch angles 0, turn radius and pitch limit set by the sliders';
  window.PlannerInfo = {
    dubins: {
      how: 'The shortest path is one of six words formed from two or three segments, each a turn at the minimum radius (L or R) or a straight line (S). Every feasible word is computed in closed form and the list is sorted by length.',
      params: planar + '; forward motion only',
    },
    wind: {
      how: 'In a uniform, steady wind, the problem is equivalent to reaching a goal that moves opposite to the wind. For each of the six words, the travel time is found by a numerical root search.',
      params: 'airspeed 1; wind uniform and constant in time; root search step 0.05 time units',
    },
    asymmetric: {
      how: 'The minimum turn radii to the left and to the right differ. The six words are solved in closed form with the two radii, and the list is sorted by length.',
      params: 'unit speed; left turn radius set by the slider; right turn radius twice that value',
    },
    multispeed: {
      how: 'Each segment of a word has its own constant speed, with the straight segment at the maximum speed. Every combination of word and segment speeds is solved in closed form and sorted by travel time.',
      params: 'maximum speed 1; minimum speed 0.3; turn radius at maximum speed set by the slider',
    },
    'reeds-shepp': {
      how: 'The car may drive forward and in reverse. Candidate words with at most two reversals are computed from the Reeds–Shepp formulas and their symmetries, and are sorted by length.',
      params: 'speed \\(+1\\) or \\(-1\\); turn radius set by the slider',
    },
    'robust-dubins': {
      how: 'The path is planned with the enlarged turn radius \\(r(1 + \\varepsilon)^2\\), so that the turn-rate limit is not exceeded under a disturbance of speed at most \\(\\varepsilon\\). The disturbance direction is not used.',
      params: 'airspeed 1; \\(\\varepsilon\\) equals the wind speed slider',
    },
    multiradius: {
      how: 'Each of the two turns of a turn-straight-turn path is assigned one of several radii. A larger radius permits a higher speed, and the radius pair with the shortest travel time is selected for each word.',
      params: mr.n + ' radii from ' + mr.rMin + ' to ' + mr.rMax + ' m; maximum speed ' + mr.vMax + ' m/s; acceleration ' + mr.accel +
        ' \\(\\mathrm{m/s^2}\\); braking ' + mr.decel + ' \\(\\mathrm{m/s^2}\\); bank angle \\(' + Math.round(mr.bank * 180 / Math.PI) + '^\\circ\\); the radius slider sets the drawing length of ' + mr.rMin + ' m',
    },
    variable: {
      how: 'The speed varies between a minimum and a maximum, and the turn radius is smaller at the minimum speed. The candidate words of the time-optimal analysis are solved numerically and sorted by travel time.',
      params: 'maximum speed 1; minimum speed ' + ratio + '; turn radius at maximum speed set by the slider; turn radius at minimum speed ' + ratio + ' times that value',
    },
    decaying: {
      how: 'The speed decreases along the path, faster while turning than while flying straight. Turn-straight-turn and turn-turn-turn words are solved for the goal and sorted by the speed remaining at arrival.',
      params: 'normalized units with initial speed 1 and maximum turn rate 1; \\(k = ' + ds.k + '\\); \\(\\delta = ' + ds.d + '\\)' +
        ' (speed decreases at the rate \\(k + \\delta\\) on a turn and \\(k\\) on a straight segment); each turn at most \\(4\\pi\\)',
    },
    'airplane-owen': {
      how: 'A planar Dubins path is flown with a constant climb angle. If the altitude change is too large for the pitch limit, the path is lengthened with an added arc or with full turns of a helix.',
      params: climb,
    },
    'curvature-pitch': {
      how: 'One Dubins path is computed in the horizontal plane and a second one in the plane of horizontal distance and altitude. The horizontal turn radius is then varied numerically to shorten the combined path.',
      params: climb,
    },
    'airplane-time': {
      how: 'The travel time is bounded below by the slower of the horizontal and vertical motions. A path that attains this bound is constructed, with circles added for large altitude changes.',
      params: 'horizontal speed 1; maximum climb speed equal to the tangent of the pitch angle slider; start altitude 0',
    },
    sphere: {
      how: 'On a sphere, a turn is an arc of a small circle and a straight segment is an arc of a great circle. All candidate words for the chosen turn radius are computed and sorted by length.',
      params: 'unit sphere; turn radius set by the slider (at most 0.86)',
    },
  };
})();
