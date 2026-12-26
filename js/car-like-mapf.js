// Multi-agent path finding for car-like vehicles: conflict-based search over
// space-time hybrid-state A*. No DOM access. Needs reeds-shepp.js.
//
// Method: L. Wen, Y. Liu, and H. Li, "CL-MAPF: Multi-Agent Path Finding for
// Car-Like robots with kinematic and spatiotemporal constraints," Robotics and
// Autonomous Systems, 2022, doi:10.1016/j.robot.2021.103997.
//
// This is an unofficial, simplified version of the authors' C++ code, CL-CBS
// (https://github.com/APRIL-ZJU/CL-CBS). The motion primitives, penalties,
// goal test, and obstacle test follow that code.
//
// Notice for CL-CBS (MIT License):
//
// Copyright (c) 2020 Advanced Perception on Robotics and Intelligent Learning
// (APRIL) Lab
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

const CarMapf = (() => {
  const RS = ReedsShepp;
  const TAU = 2 * Math.PI;

  // World and vehicle parameters (meters). R is the turning radius.
  const P = {
    size: 30, R: 3, delta: 6.75 * 6 * Math.PI / 180, width: 2, front: 2, back: 1,
    turning: 1.5, reversing: 2, switching: 2, checks: 4, margin: 0.15, lowLimit: 20000, highLimit: 200,
  };
  const STEP = P.R * P.delta;      // distance traveled in one time step

  const mod = (a) => ((a % TAU) + TAU) % TAU;

  // Pose after a distance s (negative in reverse) with turn k (+1, 0, -1).
  function move(q, k, s) {
    if (!k) return { x: q.x + s * Math.cos(q.th), y: q.y + s * Math.sin(q.th), th: q.th };
    const th = q.th + k * s / P.R;
    return {
      x: q.x + k * P.R * (Math.sin(th) - Math.sin(q.th)),
      y: q.y - k * P.R * (Math.cos(th) - Math.cos(q.th)),
      th,
    };
  }

  // Poses at equal fractions of one step, ending at the end of the step.
  const sweep = (q, turn, s) => Array.from({ length: P.checks }, (_, j) => move(q, turn, s * (j + 1) / P.checks));

  // Overlap of two vehicle bodies (rectangles with a small margin), by the
  // separating axis test.
  function overlap(a, b) {
    const half = (P.front + P.back) / 2 + P.margin / 2, mid = (P.front - P.back) / 2, w = (P.width + P.margin) / 2;
    const ca = Math.cos(a.th), sa = Math.sin(a.th), cb = Math.cos(b.th), sb = Math.sin(b.th);
    const dx = b.x + mid * cb - a.x - mid * ca, dy = b.y + mid * sb - a.y - mid * sa;
    for (const [ux, uy] of [[ca, sa], [-sa, ca], [cb, sb], [-sb, cb]]) {
      const reach = half * (Math.abs(ux * ca + uy * sa) + Math.abs(ux * cb + uy * sb))
        + w * (Math.abs(uy * ca - ux * sa) + Math.abs(uy * cb - ux * sb));
      if (Math.abs(dx * ux + dy * uy) >= reach) return false;
    }
    return true;
  }

  // The reference point is inside the map, and no circular obstacle {x, y, r}
  // enters the body enlarged by the obstacle radius.
  function free(q, obstacles) {
    if (q.x < 0 || q.x > P.size || q.y < 0 || q.y > P.size) return false;
    const c = Math.cos(q.th), s = Math.sin(q.th);
    return obstacles.every((o) => {
      const dx = o.x - q.x, dy = o.y - q.y, u = c * dx + s * dy, v = -s * dx + c * dy;
      const g = o.r + P.margin;
      return !(u > -P.back - g && u < P.front + g && Math.abs(v) < P.width / 2 + g);
    });
  }

  const clash = (a, b) => a.some((q, j) => overlap(q, b[j]));

  // A constraint {t, poses} keeps a vehicle clear of the poses that another
  // vehicle has at time t, during the time steps t - k to t + k.
  function allowed(time, poses, constraints, k) {
    return constraints.every((c) => Math.abs(time - c.t) > k || !clash(poses, c.poses));
  }

  function push(heap, item) {
    let i = heap.length;
    heap.push(item);
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (heap[p].f <= item.f) break;
      heap[i] = heap[p]; i = p;
    }
    heap[i] = item;
  }
  function pop(heap) {
    const top = heap[0], last = heap.pop();
    let i = 0;
    while (2 * i + 1 < heap.length) {
      let j = 2 * i + 1;
      if (j + 1 < heap.length && heap[j + 1].f < heap[j].f) j++;
      if (heap[j].f >= last.f) break;
      heap[i] = heap[j]; i = j;
    }
    if (heap.length) heap[i] = last;
    return top;
  }

  // Reeds-Shepp path from a search node to the goal, cut into time steps.
  // Returns null if a step leaves the free space or breaks a constraint.
  function shot(node, goal, obstacles, constraints, k) {
    const best = RS.candidates(node.end, goal, P.R)[0];
    if (!best) return null;
    let q = node.end, t = node.t;
    const steps = [];
    for (const [letter, value] of best.segs) {
      const turn = letter === 'L' ? 1 : letter === 'R' ? -1 : 0, total = value * P.R;
      for (let left = Math.abs(total); left > 1e-6; left -= STEP) {
        const s = Math.sign(total) * Math.min(STEP, left);
        const poses = sweep(q, turn, s);
        t += 1;
        if (!poses.every((p) => free(p, obstacles)) || !allowed(t, poses, constraints, k)) return null;
        q = poses[P.checks - 1];
        steps.push({ poses, end: q, turn, s });
      }
    }
    return steps;
  }

  // Space-time hybrid-state A* for one vehicle: {steps, length} or null.
  function lowLevel(start, goal, obstacles, constraints, k) {
    // The vehicle stays at the goal, so it may not arrive before this time.
    let earliest = -1, horizon = 0;
    for (const c of constraints) {
      horizon = Math.max(horizon, c.t + k);
      if (c.poses.some((q) => overlap(goal, q))) earliest = Math.max(earliest, c.t + k);
    }
    const h = (q) => {
      const best = RS.candidates(q, goal, P.R)[0];
      return Math.max(Math.hypot(goal.x - q.x, goal.y - q.y), best ? best.length : 0);
    };
    // Times after the last constraint share one cell.
    const key = (q, t) => [Math.floor(q.x / STEP), Math.floor(q.y / STEP),
      Math.floor(mod(q.th) / P.delta), Math.min(t, horizon + 1)].join();
    const root = { end: start, t: 0, g: 0, f: h(start), dir: 1, turn: 0, s: 0, parent: null };
    const open = [root], cost = new Map([[key(start, 0), 0]]), closed = new Set();
    for (let count = 0; open.length && count < P.lowLimit;) {
      const node = pop(open), id = key(node.end, node.t);
      if (closed.has(id)) continue;
      closed.add(id);
      count++;
      if (Math.hypot(goal.x - node.end.x, goal.y - node.end.y) <= 3 * (P.front + P.back)) {
        const tail = shot(node, goal, obstacles, constraints, k);
        if (tail && node.t + tail.length > earliest) {
          const head = [];
          for (let n = node; n.parent; n = n.parent) head.unshift({ poses: n.poses, end: n.end, turn: n.turn, s: n.s });
          const steps = [...head, ...tail];
          return { start, steps, length: steps.reduce((a, q) => a + Math.abs(q.s), 0) };
        }
      }
      // Six motions and one wait.
      for (const [turn, sign] of [[0, 1], [1, 1], [-1, 1], [0, -1], [1, -1], [-1, -1], [0, 0]]) {
        const s = sign * STEP, t = node.t + 1;
        const poses = sweep(node.end, turn, s), end = poses[P.checks - 1];
        if (!poses.every((p) => free(p, obstacles)) || !allowed(t, poses, constraints, k)) continue;
        let step = STEP;
        if (sign) {
          if (turn) step *= P.turning;
          if (sign !== node.dir) step *= P.switching;
          if (sign < 0) step *= P.reversing;
        }
        const g = node.g + step, next = key(end, t);
        if (closed.has(next) || (cost.has(next) && cost.get(next) <= g)) continue;
        cost.set(next, g);
        push(open, { end, poses, t, g, f: g + h(end), dir: sign || node.dir, turn, s, parent: node });
      }
    }
    return null;
  }

  // Poses of a path during time step t. A vehicle that has arrived stays at its
  // goal.
  function at(path, t) {
    const n = path.steps.length;
    if (t > 0 && t <= n) return path.steps[t - 1].poses;
    return Array(P.checks).fill(t > 0 && n ? path.steps[n - 1].end : path.start);
  }

  function firstConflict(paths) {
    const last = Math.max(...paths.map((p) => p.steps.length));
    for (let t = 0; t <= last; t++) {
      const poses = paths.map((p) => at(p, t));
      for (let i = 0; i < poses.length; i++)
        for (let j = i + 1; j < poses.length; j++)
          if (clash(poses[i], poses[j])) return { t, i, j, poses };
    }
    return null;
  }

  // Conflict-based search. agents are {start, goal}. Returns {paths, nodes} or
  // {reason, nodes}.
  function solve(agents, obstacles = [], k = 1) {
    for (let i = 0; i < agents.length; i++) {
      const { start, goal } = agents[i];
      if (!free(start, obstacles) || !free(goal, obstacles)) return { reason: `the start or goal of vehicle ${i + 1} is blocked`, nodes: 0 };
      for (let j = 0; j < i; j++)
        if (overlap(start, agents[j].start) || overlap(goal, agents[j].goal))
          return { reason: `the starts or goals of vehicles ${j + 1} and ${i + 1} overlap`, nodes: 0 };
    }
    const total = (paths) => paths.reduce((a, p) => a + p.length, 0);
    const paths = agents.map((a) => lowLevel(a.start, a.goal, obstacles, [], k));
    const failed = paths.findIndex((p) => !p);
    if (failed >= 0) return { reason: `no path was found for vehicle ${failed + 1}`, nodes: 0 };
    const open = [{ f: total(paths), paths, constraints: agents.map(() => []) }];
    let nodes = 0;
    while (open.length && nodes < P.highLimit) {
      const node = pop(open);
      nodes++;
      const c = firstConflict(node.paths);
      if (!c) return { paths: node.paths, nodes };
      for (const [i, j] of [[c.i, c.j], [c.j, c.i]]) {
        const constraints = node.constraints.slice();
        constraints[i] = [...constraints[i], { t: c.t, poses: c.poses[j] }];
        const path = lowLevel(agents[i].start, agents[i].goal, obstacles, constraints[i], k);
        if (!path) continue;
        const next = node.paths.slice();
        next[i] = path;
        push(open, { f: total(next), paths: next, constraints });
      }
    }
    return { reason: 'the search limit was reached without a conflict-free set of paths', nodes };
  }

  // Pose at a continuous time tau (in time steps).
  function poseAt(path, tau) {
    const t = Math.floor(tau);
    const from = at(path, t)[P.checks - 1];
    if (t >= path.steps.length) return from;
    const q = path.steps[t];
    return move(from, q.turn, q.s * (tau - t));
  }

  return { P, STEP, move, overlap, free, lowLevel, firstConflict, solve, poseAt };
})();

if (typeof module !== 'undefined') module.exports = CarMapf;
